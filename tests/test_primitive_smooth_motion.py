"""Primitive motion regressions; SDK and feedback are simulated, no CAN access."""
import sys
from pathlib import Path
from collections import OrderedDict
from types import SimpleNamespace
import threading
import time
import unittest
from unittest.mock import Mock
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'primitives/primitive-agilex-piper-arm-rbnx'))
from piper_ctl.pick_adapter import PiperPickAdapter
from piper_ctl.feedback_ros import FeedbackPublisher


class SmoothMotionTests(unittest.TestCase):
    def test_gripper_restart_does_not_invent_empty_contact(self):
        arm = self.adapter()
        arm.width_max = .08
        arm.holding_min = .005
        arm.holding_effort = .1
        arm.last_gripper_action = None
        self.assertEqual(arm._grasp_state(.04, .4, False, True), 0)
        self.assertEqual(arm._grasp_state(.0796, .07, False, True), 1)
        self.assertEqual(arm._grasp_state(.0796, .07, True, True), 0)
        arm.last_gripper_action = 'CLOSE'
        self.assertEqual(arm._grasp_state(.04, .4, False, True), 2)
        self.assertEqual(arm._grasp_state(0., .4, False, True), 1)

    def test_joint_feedback_preserves_measurement_stamp_and_rejects_stale(self):
        feedback = FeedbackPublisher.__new__(FeedbackPublisher)
        feedback.adapter = SimpleNamespace(frame='arm/base_link', state_snapshot=Mock(return_value=dict(
            sampled_at_unix_s=1000.25, joints_rad=[.1]*6)))
        feedback.publisher = Mock()
        feedback.message_type = lambda: SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace()))
        feedback.publish()
        msg = feedback.publisher.publish.call_args[0][0]
        self.assertEqual(msg.header.stamp.sec, 1000)
        self.assertEqual(msg.header.stamp.nanosec, 250000000)
        self.assertEqual(msg.position, [.1]*6)
        self.assertEqual(msg.name, [f'joint{i}' for i in range(1, 7)])
        feedback.adapter.state_snapshot.side_effect = ValueError('STALE_FEEDBACK')
        feedback.publish()
        self.assertEqual(feedback.publisher.publish.call_count, 1)

    def adapter(self):
        arm = PiperPickAdapter.__new__(PiperPickAdapter)
        arm.lock = threading.RLock()
        arm.sample_condition = threading.Condition(arm.lock)
        arm.cancel = threading.Event()
        arm.timeout = .5
        arm.operations = {'run': {}}
        arm.active = 'run'
        arm.sdk = Mock()
        arm._ready = Mock(return_value=dict(sampled_at_unix_s=time.time()+1,
            stationary=True, joints_rad=[0]*6))
        return arm

    def test_one_mode_command_and_all_waypoints_sent(self):
        arm = self.adapter()
        route = [np.zeros(6) for _ in range(4)]
        arm._move('run', route, 8)
        arm.sdk.MotionCtrl_2.assert_called_once_with(1, 1, 8)
        self.assertEqual(arm.sdk.JointCtrl.call_count, 4)
        self.assertEqual(arm.operations['run']['state'], 'SUCCEEDED')
        arm.sdk.MotionCtrl_1.assert_not_called()

    def test_fault_stops_before_next_waypoint(self):
        arm = self.adapter()
        arm._ready.side_effect = [arm._ready.return_value, arm._ready.return_value, ValueError('DEVICE_NOT_READY')]
        arm._move('run', [np.zeros(6), np.zeros(6)], 8)
        self.assertEqual(arm.operations['run']['state'], 'FAILED')
        self.assertEqual(arm.sdk.JointCtrl.call_count, 1)
        arm.sdk.MotionCtrl_1.assert_called_once_with(1, 0, 0)

    def test_cancel_before_dispatch_sends_no_motion(self):
        arm = self.adapter()
        arm.cancel.set()
        arm._move('run', [np.zeros(6)], 8)
        self.assertEqual(arm.operations['run']['state'], 'CANCELED')
        arm.sdk.MotionCtrl_2.assert_not_called()
        arm.sdk.JointCtrl.assert_not_called()

    def test_moving_feedback_is_never_success(self):
        arm = self.adapter()
        arm.timeout = .06
        arm._ready.return_value['stationary'] = False
        arm._move('run', [np.zeros(6)], 8)
        self.assertEqual(arm.operations['run']['state'], 'FAILED')
        arm.sdk.MotionCtrl_1.assert_called_once()

    def test_ik_cache_requires_same_pose_and_same_seed(self):
        arm = self.adapter()
        arm.ik_cache = OrderedDict()
        arm.ik_cache_lock = threading.Lock()
        arm._pose = lambda value: np.asarray(value, dtype=float)
        arm.solver = Mock()
        arm.solver.solve_pose_matrix.return_value = SimpleNamespace(success=True, joints_rad=np.zeros(6))
        arm.solver.chain.forward_kinematics.return_value.matrix.return_value = np.eye(4)
        target = np.eye(4)
        result = arm._ik(target, [0]*6)
        result[0] = 99
        self.assertEqual(arm._ik(target, [0]*6)[0], 0)
        self.assertEqual(arm.solver.solve_pose_matrix.call_count, 1)
        arm._ik(target, [.001]*6)
        self.assertEqual(arm.solver.solve_pose_matrix.call_count, 2)
        target[0, 3] = .001
        arm._ik(target, [.001]*6)
        self.assertEqual(arm.solver.solve_pose_matrix.call_count, 3)


if __name__ == '__main__':
    unittest.main()
