"""Deployment boundaries; each project imports with no sibling or parent path."""
import os
from pathlib import Path
import subprocess
import sys
import unittest


FIRMWARE = Path(__file__).resolve().parents[1]
SHARED = {'protocol.py', 'jsoncodec.py'}
CONTROLLER = SHARED | {
    'AbstractLink.py', 'config.py', 'main.py', 'controller.py', 'joystickbit.py', 'TransformNR.py',
    'DHLink.py', 'DHParameterKinematics.py', 'DefaultDhSolver.py',
    'DynamicWalking.py', 'WalkingDriveEngine.py', 'WalkingLeg.py', 'WalkingMath.py',
}
ROBOT = SHARED | {'main.py', 'receiver.py', 'wukong.py', 'config.py'}


class DeploymentTests(unittest.TestCase):
    def run_project(self, folder, script, *arguments):
        environment = os.environ.copy()
        environment.pop('PYTHONPATH', None)
        result = subprocess.run(
            [sys.executable, '-I', '-B', '-c', script, *arguments],
            cwd=FIRMWARE / folder, env=environment,
            stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True,
        )
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)

    def test_projects_have_complete_distinct_module_sets(self):
        for folder, expected in [('Controller', CONTROLLER), ('Robot', ROBOT)]:
            with self.subTest(folder=folder):
                self.assertEqual({p.name for p in (FIRMWARE / folder).glob('*.py')}, expected)
        self.assertEqual(list(FIRMWARE.glob('*.py')), [])
        self.assertEqual(len(ROBOT), 6)
        self.assertEqual(len(CONTROLLER), 15)

    def test_shared_sources_are_byte_identical(self):
        for name in SHARED:
            with self.subTest(module=name):
                self.assertEqual((FIRMWARE / 'Controller' / name).read_bytes(),
                                 (FIRMWARE / 'Robot' / name).read_bytes())

    def test_all_modules_import_in_isolation_including_entry_points(self):
        script = '''
import importlib
from pathlib import Path
import sys
import time
import types
project = Path.cwd().resolve()
sys.path.insert(0, str(project))
assert str(project.parent) not in sys.path
assert str(project.parent / ('Robot' if project.name == 'Controller' else 'Controller')) not in sys.path
# Only hardware-specific APIs are stubbed; firmware imports must resolve locally;
sys.modules['microbit'] = types.ModuleType('microbit')
sys.modules['radio'] = types.ModuleType('radio')
time.ticks_ms = lambda: 0
time.ticks_diff = lambda current, previous: current - previous
for path in sorted(project.glob('*.py')):
    module = importlib.import_module(path.stem)
    assert Path(module.__file__).resolve().parent == project
assert callable(sys.modules['main'].main)
if project.name == 'Robot':
    forbidden = {'AbstractLink', 'controller', 'joystickbit', 'TransformNR', 'DHLink',
                 'DHParameterKinematics', 'DefaultDhSolver', 'DynamicWalking',
                 'WalkingDriveEngine', 'WalkingLeg', 'WalkingMath'}
    assert not forbidden.intersection(sys.modules)
'''
        for folder in ('Controller', 'Robot'):
            with self.subTest(folder=folder):
                self.run_project(folder, script)

    def test_example_configurations_validate_in_their_projects(self):
        script = '''
from pathlib import Path
import sys
sys.path.insert(0, str(Path.cwd()))
import config
load = config.load
validate = config.validate_controller if Path.cwd().name == 'Controller' else config.validate_receiver
for filename in sys.argv[1:]:
    validate(load(filename))
'''
        self.run_project('Controller', script, str(FIRMWARE / 'examples' / 'controller_config.json'))
        receivers = sorted((FIRMWARE / 'examples').glob('*/receiver_config.json'))
        self.assertEqual(len(receivers), 2)
        self.run_project('Robot', script, *(str(path) for path in receivers))


    def test_stock_v2_without_native_json_imports_and_loads_examples(self):
        script = """
import builtins
from pathlib import Path
import sys
import time
import types
project = Path.cwd().resolve()
sys.path.insert(0, str(project))
sys.modules['microbit'] = types.ModuleType('microbit')
sys.modules['radio'] = types.ModuleType('radio')
time.ticks_ms = lambda: 0
time.ticks_diff = lambda current, previous: current - previous
original = builtins.__import__
def stock_import(name, *args, **kwargs):
    if name in ('json', 'ujson'):
        raise ImportError('Stock micro:bit has no ' + name)
    return original(name, *args, **kwargs)
builtins.__import__ = stock_import
import main
import config
import jsoncodec
assert callable(main.main)
for module in (main, config, jsoncodec):
    assert Path(module.__file__).resolve().parent == project
assert config.json is jsoncodec
assert jsoncodec._native is None
validate = config.validate_controller if project.name == 'Controller' else config.validate_receiver
for filename in sys.argv[1:]:
    expected = validate(config.load(filename))
    assert validate(config.load('missing-config.json', Path(filename).read_text())) == expected
if project.name == 'Robot':
    local = {name for name, module in sys.modules.items()
             if getattr(module, '__file__', None)
             and Path(module.__file__).resolve().parent == project}
    assert local == {'main', 'receiver', 'wukong', 'protocol', 'config', 'jsoncodec'}
    assert not {'AbstractLink', 'DHLink', 'DHParameterKinematics'}.intersection(sys.modules)
"""
        self.run_project('Controller', script, str(FIRMWARE / 'examples' / 'controller_config.json'))
        self.run_project('Robot', script, *(str(path) for path in
                         sorted((FIRMWARE / 'examples').glob('*/receiver_config.json'))))


    def test_receiver_board_local_validation_in_isolation(self):
        script = """
from copy import deepcopy
from pathlib import Path
import sys
sys.path.insert(0, str(Path.cwd()))
import config
assert Path(config.__file__).resolve() == Path.cwd() / 'config.py'
assert not hasattr(config, 'validate_controller')
assert 'AbstractLink' not in sys.modules
base = dict(schema_version=1, servo_count=8, board='board', robot='robot',
            radio=dict(group=0, channel=83), links=[
                dict(board='board', kind='revolute', channel=0, lower=0, upper=180)])
assert config.validate_receiver(base) is base

def reject(value):
    try:
        config.validate_receiver(value)
    except ValueError:
        return
    raise AssertionError('Accepted invalid receiver config: ' + repr(value))

for field, values in [('schema_version', [0, 2, True, 1.0]),
                      ('servo_count', [7, 9, 8.0]),
                      ('board', ['', 'x' * (config.MAX_ID_BYTES + 1)]),
                      ('robot', ['', 'x' * (config.MAX_ID_BYTES + 1)])]:
    for value in values:
        candidate = deepcopy(base)
        candidate[field] = value
        reject(candidate)
for field, values in [('group', [-1, 256, True]), ('channel', [-1, 84, 1.0])]:
    for value in values:
        candidate = deepcopy(base)
        candidate['radio'][field] = value
        reject(candidate)
for kind in ('revolute', 'prismatic', 'motor'):
    valid = deepcopy(base)
    link = valid['links'][0]
    link['kind'] = kind
    link['lower'], link['upper'] = (-100, 100) if kind == 'motor' else (0, 180)
    maximum = 1 if kind == 'motor' else 7
    link['channel'] = maximum
    config.validate_receiver(valid)
    for field, values in [('lower', [float('nan'), float('inf'), -float('inf'), True,
                                    link['lower'] - 1, link['upper'] + 1]),
                          ('upper', [float('nan'), float('inf'), -float('inf'), False,
                                    link['upper'] + 1, link['lower'] - 1]),
                          ('channel', [-1, maximum + 1, True, 0.0]),
                          ('board', ['other']), ('kind', ['unknown'])]:
        for value in values:
            candidate = deepcopy(valid)
            candidate['links'][0][field] = value
            reject(candidate)
    duplicate = deepcopy(valid)
    duplicate['links'].append(dict(link))
    reject(duplicate)
# Positional kinds share ports; motors have their own port namespace;
duplicate = deepcopy(base)
duplicate['links'].append(dict(base['links'][0], kind='prismatic'))
reject(duplicate)
separate = deepcopy(base)
separate['links'].append(dict(board='board', kind='motor', channel=0, lower=-100, upper=100))
config.validate_receiver(separate)
# Engineering calibration metadata is not needed to apply hardware targets;
extra = deepcopy(base)
extra['links'][0].update(name='unused', scale=0, offset='unused')
config.validate_receiver(extra)
"""
        self.run_project('Robot', script)


if __name__ == '__main__':
    unittest.main()
