"""Exported engineering state and world-space model reconstruction."""
import copy
from pathlib import Path
import unittest
from unittest.mock import Mock

from test_runtime import robot_config
from config import load, validate_controller
from controller import Controller
from TransformNR import TransformNR


class ModelStateTests(unittest.TestCase):
    def config(self):
        return dict(schema_version=1, robots=[robot_config()])

    def test_initial_vectors_reject_missing_bad_counts_and_nonfinite(self):
        for value in ([], [0], [0, 0, 0, 0], None, '000', 0,
                      [float('nan'), 0, 0], [0, float('inf'), 0],
                      [0, 0, -float('inf')], [True, 0, 0], ['0', 0, 0],
                      [91, 0, 0], [-91, 0, 0]):
            config = self.config()
            config['robots'][0]['limbs'][0]['initial_joints'] = value
            radio = Mock()
            with self.subTest(value=value), self.assertRaises(ValueError):
                Controller(config, radio)
            radio.send_bytes.assert_not_called()
        config = self.config()
        del config['robots'][0]['limbs'][0]['initial_joints']
        with self.assertRaises(ValueError):
            validate_controller(config)

    def test_each_link_must_be_referenced_exactly_once(self):
        for mutation in ('unreferenced', 'shared', 'duplicate', 'unknown'):
            config = self.config()
            robot = config['robots'][0]
            limb = robot['limbs'][0]
            if mutation == 'unreferenced':
                robot['limbs'].pop()
            elif mutation == 'shared':
                extra = copy.deepcopy(limb)
                extra['name'] += '-copy'
                robot['limbs'].append(extra)
            elif mutation == 'duplicate':
                limb['links'][1] = limb['links'][0]
            else:
                limb['links'][0] = 'missing'
            with self.subTest(mutation=mutation), self.assertRaises(ValueError):
                validate_controller(config)

    def test_initial_values_use_signed_calibration_without_quantization(self):
        for value in (-160, 160, 0, 159.8):
            config = self.config()
            robot = config['robots'][0]
            robot['links'][0].update(scale=-2, offset=90, lower=10, upper=170)
            robot['limbs'][0]['initial_joints'][0] = value
            radio = Mock()
            controller = Controller(config, radio)
            self.assertEqual(controller.joints[robot['links'][0]['name']], value)
            radio.send_bytes.assert_not_called()
        for value in (-160.01, 160.01):
            config['robots'][0]['limbs'][0]['initial_joints'][0] = value
            with self.assertRaises(ValueError):
                validate_controller(config)

    def test_nonzero_pose_load_select_and_drive_do_not_send(self):
        config = self.config()
        first = config['robots'][0]
        first['drive'] = dict(type='carl_dynamic_walking')
        for limb in first['limbs']:
            limb.update(initial_joints=[10, -20, 30], role='leg')
        second = copy.deepcopy(first)
        second['id'] = 'second'
        second['radio']['channel'] += 1
        for limb in second['limbs']:
            limb['initial_joints'] = [-15, 25, -35]
        config['robots'].append(second)
        radio = Mock()
        controller = Controller(config, radio)
        for index in (0, 1, 0):
            controller.select_robot(index)
            robot = config['robots'][index]
            expected = {name: value for limb in robot['limbs']
                        for name, value in zip(limb['links'], limb['initial_joints'])}
            self.assertEqual(controller.joints, expected)
            controller.enable_drive()
            for leg in controller.driver.legs:
                self.assertEqual(leg.joints, controller.limb_configs[leg.name]['initial_joints'])
            radio.send_bytes.assert_not_called()
        limb = first['limbs'][0]
        controller.command_limb_joints(limb['name'], [1, 2, 3])
        radio.send_bytes.assert_called_once()
        self.assertEqual(limb['initial_joints'], [10, -20, 30])
        radio.reset_mock()
        controller.select_robot(0)
        self.assertEqual(controller.joints[limb['links'][0]], 10)
        radio.send_bytes.assert_not_called()

    def test_explicit_limb_command_uses_initialized_pose_and_world_frame(self):
        config = self.config()
        robot = config['robots'][0]
        limb = robot['limbs'][0]
        limb['initial_joints'] = [10, -20, 30]
        robot['fiducial_to_global'] = TransformNR(100, 200, 300).matrix
        robot['robot_to_fiducial'] = TransformNR(4, 5, 6).matrix
        limb['base_transform'] = TransformNR(7, 8, 9).matrix
        radio = Mock()
        controller = Controller(config, radio)
        target = controller.limb_frame(limb['name']).times(
            controller.chains[limb['name']].forwardKinematics(limb['initial_joints']))
        controller.command_limb(limb['name'], target)
        for name, value in zip(limb['links'], limb['initial_joints']):
            self.assertAlmostEqual(controller.joints[name], value)
        radio.send_bytes.assert_called_once()

    def test_world_link_and_marker_poses_preserve_dh_chain(self):
        config = self.config()
        robot = config['robots'][0]
        robot['links'] = robot['links'][:2]
        robot['limbs'] = robot['limbs'][:1]
        limb = robot['limbs'][0]
        limb['links'] = limb['links'][:2]
        limb['dh'] = [dict(theta=0, d=0, r=10, alpha=0),
                      dict(theta=0, d=2, r=5, alpha=0)]
        limb['initial_joints'] = [90, 7]
        robot['links'][1]['kind'] = 'prismatic'
        robot['fiducial_to_global'] = [[0, -1, 0, 100], [1, 0, 0, 0],
                                       [0, 0, 1, 0], [0, 0, 0, 1]]
        robot['robot_to_fiducial'] = TransformNR(3, 0, 0).matrix
        limb['base_transform'] = TransformNR(0, 4, 0).matrix
        limb['fiducial_to_global'] = TransformNR(1000, 2000, 3000).matrix
        robot['links'][0]['fiducial_transform'] = [[0, -1, 0, 0], [1, 0, 0, 2],
                                                  [0, 0, 1, 0], [0, 0, 0, 1]]
        robot['links'][1]['fiducial_transform'] = TransformNR(0, 0, 3).matrix
        radio = Mock()
        controller = Controller(config, radio)
        poses = controller.link_poses()
        markers = controller.link_fiducial_poses()
        expected = [(86, 3, 0), (81, 3, 9)]
        for name, xyz in zip(limb['links'], expected):
            for actual, target in zip((poses[name].getX(), poses[name].getY(), poses[name].getZ()), xyz):
                self.assertAlmostEqual(actual, target)
        first, second = limb['links']
        self.assertAlmostEqual(markers[first].getY(), 1)
        self.assertAlmostEqual(markers[first].matrix[1][0], -1)
        self.assertAlmostEqual(markers[second].getZ(), 12)
        endpoint = controller.chains[limb['name']].forwardKinematics([90, 7])
        self.assertAlmostEqual(endpoint.getX(), 0)
        self.assertAlmostEqual(endpoint.getY(), 15)
        self.assertAlmostEqual(endpoint.getZ(), 9)
        before = poses[second].matrix
        robot['links'][0]['fiducial_transform'] = TransformNR(500, 600, 700).matrix
        self.assertEqual(controller.link_poses()[second].matrix, before)
        radio.send_bytes.assert_not_called()

    def test_link_markers_require_finite_homogeneous_matrices(self):
        for value in ([], [[0] * 4] * 4,
                      [[1, 0, 0, float('nan')], [0, 1, 0, 0],
                       [0, 0, 1, 0], [0, 0, 0, 1]]):
            config = self.config()
            config['robots'][0]['links'][0]['fiducial_transform'] = value
            with self.subTest(value=value), self.assertRaises(ValueError):
                validate_controller(config)
        config = self.config()
        del config['robots'][0]['links'][0]['fiducial_transform']
        with self.assertRaises(ValueError):
            validate_controller(config)

    def test_renamed_example_loads_without_motion(self):
        path = Path(__file__).resolve().parents[1] / 'examples' / 'controller.json'
        radio = Mock()
        controller = Controller(load(str(path)), radio)
        self.assertEqual(len(controller.link_poses()), 12)
        self.assertEqual(len(controller.link_fiducial_poses()), 12)
        radio.send_bytes.assert_not_called()


if __name__ == '__main__':
    unittest.main()
