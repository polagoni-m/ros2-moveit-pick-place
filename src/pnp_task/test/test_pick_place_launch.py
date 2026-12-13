"""Integration test: headless Gazebo + ros2_control + MoveIt 2 + perception + BT.

Starts the full stack, asks the task node for exactly one pick-and-place cycle using the
RGB-D perception pipeline, and checks the result twice: the behaviour tree must report
success, and Gazebo's ground-truth pose of some object must be inside the bin of its
colour. Enabled with -DPNP_INTEGRATION_TESTS=ON (needs a machine that can run Gazebo).
"""
import os
import time
import unittest

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
import launch_testing
import launch_testing.actions
import pytest
import rclpy
from tf2_msgs.msg import TFMessage

from pnp_eval import scene as sc
from pnp_interfaces.srv import RunTask


@pytest.mark.launch_test
def generate_test_description():
    share = get_package_share_directory('pnp_task')
    return LaunchDescription([
        # software rendering for the camera sensor, isolated gz transport partition
        SetEnvironmentVariable('LIBGL_ALWAYS_SOFTWARE', '1'),
        SetEnvironmentVariable('GZ_PARTITION', f'pnp_launch_test_{os.getpid()}'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'pick_place.launch.py')),
            launch_arguments={'headless': 'true'}.items()),
        launch_testing.actions.ReadyToTest(),
    ])


class TestOnePick(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node('pnp_integration_test')
        cls.gt = {}
        cls.node.create_subscription(TFMessage, '/pnp/gt_poses', cls._on_gt, 50)
        cls.cell = sc.load_cell(os.path.join(
            get_package_share_directory('pnp_description'), 'config', 'objects.yaml'))

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    @classmethod
    def _on_gt(cls, msg):
        for t in msg.transforms:
            p = t.transform.translation
            cls.gt[t.child_frame_id] = (p.x, p.y, p.z)

    def test_one_perception_driven_pick_and_place(self):
        client = self.node.create_client(RunTask, '/pnp/run_task')
        self.assertTrue(client.wait_for_service(timeout_sec=300.0), 'task node never came up')
        future = client.call_async(RunTask.Request(use_ground_truth=False, max_picks=1))
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=400.0)
        self.assertTrue(future.done(), 'run_task did not return')
        res = future.result()
        self.assertEqual(len(res.attempts), 1, res.message)
        attempt = res.attempts[0]
        self.assertTrue(attempt.success, f'failed at {attempt.failure_stage}')
        self.assertGreater(attempt.measured_grasp_width_m, 0.006)

        t_end = time.monotonic() + 5.0
        while time.monotonic() < t_end:
            rclpy.spin_once(self.node, timeout_sec=0.1)
        outcomes = {name: sc.classify_final(name, pose, self.cell)
                    for name, pose in self.gt.items() if name in self.cell['objects']}
        self.assertEqual(len(outcomes), len(self.cell['objects']))
        self.assertEqual(sum(v == 'correct_bin' for v in outcomes.values()), 1, outcomes)
        self.assertEqual(sum(v == 'wrong_bin' for v in outcomes.values()), 0, outcomes)
