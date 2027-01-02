"""Host-only tests; extracted geometry retains source path and SHA-256."""
import copy
import json
import math
from pathlib import Path
import struct
import sys
import types
import unittest
from unittest.mock import Mock, patch

FIRMWARE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(FIRMWARE / 'Robot'))
sys.path.insert(0, str(FIRMWARE / 'Controller'))
from AbstractLink import AbstractLink
from config import validate_controller, validate_receiver, identifier
from controller import Controller
from receiver import Receiver
from DHLink import DHLink
from DefaultDhSolver import scriptJavaIKModel
from TransformNR import TransformNR
from joystickbit import JoystickBit
from wukong import WuKong
import protocol


def robot_config():
    fixture = json.loads(Path(__file__).with_name('prolific_geometry.json').read_text())
    links, limbs, boards = [], [], []
    for leg in fixture['legs']:
        names, dh = [], []
        for raw in leg['links']:
            link = dict(raw)
            dh.append(link.pop('dh'))
            link['fiducial_transform'] = TransformNR().matrix
            link['name'] = leg['name'] + '/' + link['name']
            names.append(link['name'])
            links.append(link)
            if link['board'] not in boards:
                boards.append(link['board'])
        limbs.append(dict(name=leg['name'], links=names, dh=dh, initial_joints=[0] * len(names), solver='default_dh', base_transform=TransformNR().matrix, tip_transform=TransformNR().matrix))
    return dict(schema_version=1, id='test-robot', radio=dict(group=1, channel=7), boards=[dict(id=b, type='wukong', servo_count=8) for b in boards], links=links, limbs=limbs, drive=dict(type='unsupported', reason='explicit enable required'), fiducial_to_global=TransformNR().matrix, robot_to_fiducial=TransformNR().matrix)


def receiver_config(robot, board):
    return dict(schema_version=1, board=board, robot=robot['id'], radio=robot['radio'], servo_count=8, links=[l for l in robot['links'] if l['board'] == board])


class RuntimeTests(unittest.TestCase):
    def setUp(self):
        self.robot = robot_config()
        self.radio = Mock()
        self.controller = Controller(dict(schema_version=1, robots=[self.robot]), self.radio)
        self.radio.reset_mock()

    def test_split_limb_routes_exact_channels(self):
        limb = self.robot['limbs'][2]
        self.controller.command_limb_joints(limb['name'], [1, 2, 3])
        packets = [protocol.unpack(c.args[0]) for c in self.radio.send_bytes.call_args_list]
        self.assertEqual(len(packets), 2)
        self.assertEqual(protocol.decode_commands(packets[0][3]), [(0, 6, 91), (0, 7, 92)])
        self.assertEqual(protocol.decode_commands(packets[1][3]), [(0, 0, 93)])
        self.assertNotEqual(packets[0][2], packets[1][2])

    def test_controller_validates_all_before_send(self):
        with self.assertRaises(ValueError):
            self.controller.command_limb_joints(self.robot['limbs'][2]['name'], [1, 2, 1000])
        self.radio.send_bytes.assert_not_called()

    def test_receiver_address_and_telemetry_units(self):
        board_id = self.robot['boards'][0]['id']
        board, accel, compass = Mock(), Mock(), Mock()
        accel.get_values.return_value = (0, -1000, 250)
        compass.is_calibrated.return_value = False
        receiver = Receiver(receiver_config(self.robot, board_id), self.radio, board, accel, compass)
        self.assertFalse(receiver.receive(protocol.commands('other', board_id, [(0, 0, 90)])))
        board.servo.assert_not_called()
        self.assertTrue(receiver.receive(protocol.commands(self.robot['id'], board_id, [(0, 0, 90)])))
        self.assertEqual(protocol.decode_telemetry(protocol.unpack(self.radio.send_bytes.call_args.args[0])[3]), (0, -1000, 250, -1))
        compass.is_calibrated.return_value = True
        compass.heading.return_value = 123
        receiver.receive(protocol.commands(self.robot['id'], board_id, [(0, 0, 90)]))
        self.assertEqual(protocol.decode_telemetry(protocol.unpack(self.radio.send_bytes.call_args.args[0])[3])[-1], 123)

    def test_bad_batch_never_applies_first_motor(self):
        board_id = self.robot['boards'][0]['id']
        cfg = receiver_config(self.robot, board_id)
        cfg['links'].append(dict(name='motor', board=board_id, kind='motor', channel=0, scale=1, offset=0, lower=-100, upper=100))
        board = Mock()
        receiver = Receiver(cfg, self.radio, board, Mock(), Mock())
        for suffix in (struct.pack('<BBh', 0, 0, 1801), struct.pack('<BBh', 1, 0, 100), b'x', struct.pack('<BBh', 2, 0, 0)):
            with self.subTest(suffix=suffix), self.assertRaises(ValueError):
                receiver.receive(protocol.packet(1, self.robot['id'], board_id, struct.pack('<BBh', 1, 0, 300) + suffix))
            self.assertEqual(board.mock_calls, [])

    def test_fractional_lower_limit_survives_hardware_truncation(self):
        link = self.robot['links'][0]
        link['lower'] = 90.5
        self.robot['limbs'][0]['initial_joints'][0] = .6
        self.controller = Controller(dict(schema_version=1, robots=[self.robot]), self.radio)
        with self.assertRaises(ValueError):
            self.controller.command_joints({link['name']: .6})
        board = Mock()
        receiver = Receiver(receiver_config(self.robot, link['board']), self.radio, board, Mock(), Mock())
        with self.assertRaises(ValueError):
            receiver.receive(protocol.commands(self.robot['id'], link['board'], [(0, 0, 90.6)]))
        self.assertEqual(board.mock_calls, [])

    def test_drive_is_explicit_and_api_callback_is_limb_named(self):
        self.assertIsNone(self.controller.driver)
        engine = Mock()
        engine.DRIVE_TYPE = 'carl_dynamic_walking'
        self.robot['drive'] = dict(type='carl_dynamic_walking')
        with patch.dict(sys.modules, {'WalkingDriveEngine': types.SimpleNamespace(WalkingDriveEngine=engine)}):
            self.controller.enable_drive(123)
        self.assertEqual(engine.call_args.kwargs['now_ms'], 123)
        callback = engine.call_args.args[2]
        callback(self.robot['limbs'][0]['name'], [0, 0, 0])
        self.radio.send_bytes.assert_called_once()

    def test_routes_and_ids(self):
        self.assertEqual(identifier('é' * 51), 'é' * 51)
        for value in ('', 'é' * 52, 1):
            with self.assertRaises(ValueError):
                identifier(value)
        second = copy.deepcopy(self.robot)
        second['id'] = 'second'
        with self.assertRaises(ValueError):
            validate_controller(dict(schema_version=1, robots=[self.robot, second]))
        second['radio']['channel'] += 1
        validate_controller(dict(schema_version=1, robots=[self.robot, second]))
        self.assertEqual(len(self.robot['links']), 12)
        self.assertEqual(len(self.robot['boards']), 2)

    def test_invalid_packet_headers(self):
        for data in (b'', b'CD\x02xxx', b'CD\x01\x01\x00\x01x', b'CD\x01\x01\x01\x01\xffx', b'x' * 252):
            with self.subTest(data=data), self.assertRaises(ValueError):
                protocol.unpack(data)

    def test_generated_operation_names_and_largest_supported_packet(self):
        name = 'Fantastical_Moonwalker_cD5IeeuF52'
        self.assertEqual(identifier(name), name)
        commands = [(0, i, 90) for i in range(8)] + [(1, i, 0) for i in range(2)]
        packet = protocol.commands('r' * 102, 'b' * 102, commands)
        self.assertEqual(len(packet), 250)
        kind, robot, board, payload = protocol.unpack(packet)
        self.assertEqual(robot, 'r' * 102)
        self.assertEqual(board, 'b' * 102)
        self.assertEqual(len(protocol.decode_commands(payload)), 10)
        with self.assertRaises(ValueError):
            identifier('x' * 103)

    def test_wukong_exact_wire_bytes(self):
        i2c = Mock()
        board = WuKong(i2c)
        for channel, register in enumerate((3, 4, 5, 6, 7, 8, 9, 16)):
            board.servo(channel, 90.9)
            i2c.write.assert_called_with(0x10, bytes((register, 90, 0, 0)))
        board.motor(1, -32.9)
        i2c.write.assert_called_with(0x10, bytes((2, 2, 32, 0)))
        board.motor(0, 100)
        i2c.write.assert_called_with(0x10, bytes((1, 1, 100, 0)))

    def test_joystick_pins(self):
        device = Mock()
        joystick = JoystickBit(device)
        device.pin0.write_digital.assert_called_once_with(0)
        device.pin16.write_digital.assert_called_once_with(1)
        device.pin1.read_analog.return_value = 512
        device.pin2.read_analog.return_value = 0
        self.assertEqual(joystick.axes(), (0, -1))
        device.pin12.read_digital.return_value = 0
        self.assertTrue(joystick.pressed(0))

    def test_calibration_negative_scale_and_nonfinite(self):
        link = AbstractLink(dict(scale=-2, offset=90, lower=10, upper=170))
        self.assertEqual(link.toLinkUnits(40), 70)
        self.assertEqual(link.toEngineeringUnits(70), 40)
        for value in (float('nan'), float('inf'), True, 1000):
            with self.assertRaises(ValueError):
                link.toLinkUnits(value)

    def test_actual_fixture_ik_fk_and_carl_reference(self):
        # Carl's checked-in 3-axis branch; explicit independently calculated target;
        for limb in self.robot['limbs']:
            chain = self.controller.chains[limb['name']]
            theta = limb['dh'][0]['theta']
            target = TransformNR(92 * math.cos(math.radians(theta)), 92 * math.sin(math.radians(theta)), 0)
            result = chain.inverseKinematics(target, [0, 0, 0])
            for actual, expected in zip(result, [0, -25, 40]):
                self.assertAlmostEqual(actual, expected, places=9)
            for joints in ([0, 0, 0], [10, -10, 20], [-20, 15, -15]):
                target = chain.forwardKinematics(joints)
                recovered = chain.inverseKinematics(target, joints)
                for actual, expected in zip(recovered, joints):
                    self.assertAlmostEqual(actual, expected, places=8)

    def test_unsupported_and_unreachable_ik(self):
        solver = scriptJavaIKModel()
        chain = self.controller.chains[self.robot['limbs'][0]['name']].chain
        for target in (TransformNR(10000, 0, 0), TransformNR(float('nan'), 0, 0)):
            with self.assertRaises(ValueError):
                solver.inverseKinematics(target, [0, 0, 0], chain)
        with self.assertRaises(ValueError):
            solver.inverseKinematics(TransformNR(), [], [])


if __name__ == '__main__':
    unittest.main()
