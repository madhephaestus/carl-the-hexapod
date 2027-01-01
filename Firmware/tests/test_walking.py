"""Host motor-only walking tests; actual XML frames use Apache quaternion signs."""
import importlib
import json
import math
from pathlib import Path
import sys
import time
import unittest
from unittest.mock import Mock, patch

FIRMWARE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(FIRMWARE / 'Robot'))
sys.path.insert(0, str(FIRMWARE / 'Controller'))
from test_runtime import robot_config
from controller import Controller
from WalkingDriveEngine import WalkingDriveEngine
from WalkingMath import angles, java_round, rotation, scale_transform
from TransformNR import TransformNR


def walking_config():
    config = robot_config()
    fixture = json.loads(Path(__file__).with_name('prolific_geometry.json').read_text())
    for key in ('robot_to_fiducial', 'fiducial_to_global'):
        config[key] = fixture[key]
    for limb, leg in zip(config['limbs'], fixture['legs']):
        limb.update(role=leg['role'], base_transform=leg['base_transform'])
    config['drive'] = dict(type='carl_dynamic_walking')
    return config


class WalkingTests(unittest.TestCase):
    def setUp(self):
        self.config = walking_config()
        self.radio = Mock()
        self.controller = Controller(dict(schema_version=1, robots=[self.config]), self.radio)
        self.events = []
        def accept(name, joints):
            self.controller.command_limb_joints(name, joints)
            self.events.append((name, list(joints)))
        self.engine = WalkingDriveEngine(self.config, self.controller.chains, accept)

    def assertVectorAlmostEqual(self, actual, expected):
        for a, e in zip(actual, expected):
            self.assertAlmostEqual(a, e, places=8)

    def test_controller_gates_explicit_drive_type(self):
        for unsupported in ('walking', 'arbitrary_groovy', ''):
            self.config['drive']['type'] = unsupported
            with self.assertRaises(ValueError):
                self.controller.enable_drive()
            self.assertIsNone(self.controller.driver)
        self.config['drive']['type'] = WalkingDriveEngine.DRIVE_TYPE
        self.controller.enable_drive()
        self.assertIsInstance(self.controller.driver, WalkingDriveEngine)

    def test_actual_frames_groups_and_home(self):
        engine = self.engine
        self.assertEqual(len(engine.legs), 4)
        self.assertEqual(len(self.config['links']), 12)
        self.assertEqual(len(self.config['boards']), 2)
        self.assertEqual([len(group) for group in engine.groups], [2, 2])
        mounts = [(leg.mount.getX(), leg.mount.getY()) for leg in engine.legs]
        self.assertVectorAlmostEqual(mounts[0], [31, -19.9294403297959])
        self.assertEqual({leg.name for leg in engine.groups[0]}, {engine.legs[0].name, engine.legs[1].name})
        for leg in engine.legs:
            home = engine.dynamicHome(leg)
            self.assertVectorAlmostEqual(leg.solve(home), [0, 0, 0])
            self.assertAlmostEqual(engine.groundHeight(leg), home.getZ())
            self.assertNotAlmostEqual(home.getZ(), 5)
            self.assertVectorAlmostEqual([leg.inverseOffset(home).getX(), leg.inverseOffset(home).getY(), leg.inverseOffset(home).getZ()],
                                         [leg.chain.forwardKinematics([0, 0, 0]).getX(), leg.chain.forwardKinematics([0, 0, 0]).getY(), leg.chain.forwardKinematics([0, 0, 0]).getZ()])

    def test_actual_walk_all_phases_groups_and_calibrated_packets(self):
        engine = self.engine
        engine.DriveArc(rotation(x=4), 1, 0)
        phases, groups, changed = set(), set(), set()
        for now in range(20, 2021, 20):
            engine.DriveArc(rotation(x=4), 1, now)
            engine.tick(now)
            phases.add(engine.state)
            groups.add(engine.active_group)
        for name, values in self.events:
            self.assertEqual(len(values), 3)
            for link, value in zip(self.controller.chains[name].links, values):
                self.assertTrue(math.isfinite(value))
                self.assertGreaterEqual(link.toLinkUnits(value), link.lower)
                self.assertLessEqual(link.toLinkUnits(value), link.upper)
            if any(abs(value) > .1 for value in values):
                changed.add(name)
        self.assertEqual(phases, {'Rising', 'ToHome', 'ToNewTarget', 'Falling'})
        self.assertEqual(groups, {0, 1})
        self.assertEqual(changed, {leg.name for leg in engine.legs})
        self.assertGreater(len(self.events), 100)
        self.assertGreater(self.radio.send_bytes.call_count, len(self.events))

    def test_source_displacement_phase_and_scaling_formulas(self):
        engine = self.engine
        motion = rotation(azimuth=2, x=3, y=-2)
        for leg in engine.legs:
            start = leg.current()
            target = engine.global_motion.times(motion).times(leg.mount).times(leg.chain.forwardKinematics(leg.start))
            dx, dy, foot = engine.getDisplacementIncrement(leg, motion)
            self.assertAlmostEqual(dx, start.getX()-target.getX())
            self.assertAlmostEqual(dy, start.getY()-target.getY())
            result = engine.compute(leg, .37, motion)
            self.assertAlmostEqual(result.getX(), foot.getX()+.37*dx)
            self.assertAlmostEqual(result.getY(), foot.getY()+.37*dy)
            self.assertAlmostEqual(result.getZ(), engine.groundHeight(leg))
            engine.new_pose = motion
            home = engine.dynamicHome(leg)
            reverse = engine.global_motion.times(motion.inverse()).times(leg.mount).times(leg.chain.forwardKinematics(leg.start))
            expected = {
                'Rising': (start.getX()+dx*.25, start.getY()+dy*.25, 1.25),
                'ToHome': (home.getX()*.25+start.getX()*.75, home.getY()*.25+start.getY()*.75, 5),
                'ToNewTarget': (start.getX()+(start.getX()-reverse.getX())*.5,
                                start.getY()+(start.getY()-reverse.getY())*.5, 5),
                'Falling': (start.getX()+dx*.25, start.getY()+dy*.25, 3.75),
            }
            for phase, (x, y, height) in expected.items():
                target = engine._phase_target(leg, phase, .25)
                self.assertVectorAlmostEqual([target.getX(), target.getY(), target.getZ()],
                                             [x, y, engine.groundHeight(leg)+height])
        scaled = scale_transform(rotation(10, 20, 30, 2, 4, 6), .5)
        self.assertVectorAlmostEqual(angles(scaled), [5, 10, 15])
        self.assertVectorAlmostEqual([scaled.getX(), scaled.getY(), scaled.getZ()], [1, 2, 3])
        self.assertEqual(java_round(-1.5), -1)
        engine.DriveArc(rotation(x=4), 1, 0)
        self.assertEqual(engine.cycle_time, 1000)
        self.assertEqual(engine.command_ms, 990)
        self.assertAlmostEqual(engine.new_pose.getX(), 4)

    def test_latest_command_consumed_at_boundary_and_copied(self):
        engine = self.engine
        engine.DriveArc(rotation(x=2), 1, 0)
        engine.DriveArc(rotation(x=3), 1, 100)
        latest = rotation(x=-4)
        engine.DriveArc(latest, 1, 200)
        latest.matrix[0][3] = 999
        self.assertEqual(engine.new_pose.getX(), 2)
        engine.tick(1000)
        self.assertEqual(engine.new_pose.getX(), -4)
        self.assertIsNone(engine.pending)

    def test_timeout_resets_every_leg_to_home_and_idles(self):
        engine = self.engine
        engine.DriveArc(rotation(x=4), 1, 0)
        for now in range(20, 4001, 20):
            engine.tick(now)
        self.assertTrue(engine.timed_out)
        self.assertEqual(engine.lifecycle, 'idle')
        for leg in engine.legs:
            self.assertVectorAlmostEqual(leg.joints, [0, 0, 0])
        count = len(self.events)
        engine.tick(5000)
        self.assertEqual(len(self.events), count)
        engine.DriveArc(rotation(y=2), 1, 5000)
        self.assertEqual(engine.lifecycle, 'walking')

    def test_latest_command_during_reset_and_disconnect(self):
        engine = self.engine
        engine.DriveArc(rotation(x=2), 1, 0)
        engine.tick(2001)
        self.assertEqual(engine.lifecycle, 'resetting')
        engine.DriveArc(rotation(x=3), 1, 2100)
        engine.DriveArc(rotation(x=-2), 1, 2200)
        for now in range(2201, 3802, 200):
            engine.tick(now)
        self.assertEqual(engine.lifecycle, 'walking')
        self.assertEqual(engine.new_pose.getX(), -2)
        engine.disconnect()
        count = len(self.events)
        engine.tick(4000)
        self.assertEqual(len(self.events), count)
        with self.assertRaises(RuntimeError):
            engine.DriveArc(rotation(), 1, 4000)

    def test_joystick_neutral_ticks_without_refreshing_command(self):
        device, radio, controller, joystick = Mock(), Mock(), Mock(), Mock()
        controller.robot = self.config
        device.button_a.was_pressed.return_value = False
        device.button_b.was_pressed.return_value = False
        joystick.pressed.return_value = False
        joystick.axes.side_effect = [(0, 0), (.5, 1), (0, 0), (.5, 1)]
        class StopLoop(Exception):
            pass
        device.sleep.side_effect = [None, None, None, StopLoop()]
        with patch.dict(sys.modules, {'microbit': device, 'radio': radio}), \
                patch.object(time, 'ticks_ms', side_effect=[0, 20, 40, 60, 60], create=True), \
                patch.object(time, 'ticks_diff', side_effect=lambda a, b: a-b, create=True):
            sys.modules.pop('main', None)
            module = importlib.import_module('main')
            with patch.object(module, 'Controller', return_value=controller), \
                    patch.object(module, 'JoystickBit', return_value=joystick), \
                    patch.object(module, 'load', return_value={}), patch('builtins.print'):
                with self.assertRaises(StopLoop):
                    module.main()
        controller.driver.drive_velocity.assert_called_once_with(20, 0, 15, .02, 40)
        self.assertEqual([call.args[0] for call in controller.driver.tick.call_args_list], [20, 40, 60, 60])

    def test_invalid_inputs_and_minimal_microbit_math(self):
        engine = self.engine
        for seconds in (0, -1, .0001, float('inf'), float('nan')):
            with self.assertRaises(ValueError):
                engine.DriveArc(rotation(), seconds, 0)
        with self.assertRaises(ValueError):
            engine.DriveArc(rotation(x=float('nan')), 1, 0)
        with self.assertRaises(ValueError):
            engine.tick(float('nan'))
        engine.tick(1)
        with self.assertRaises(ValueError):
            engine.tick(0)
        with patch.object(math, 'isfinite', side_effect=AssertionError('unsupported')), patch.object(math, 'hypot', side_effect=AssertionError('unsupported')):
            engine.drive_velocity(20, 0, 0, .02, 2)
            engine.tick(22)
        self.assertGreater(len(self.events), 0)
        self.assertAlmostEqual(engine.new_pose.getX()/engine.cycle_time*1000, 20)


if __name__ == '__main__':
    unittest.main()
