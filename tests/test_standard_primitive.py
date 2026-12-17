"""Verify the standard adapter refuses unsafe/replayed commands without hardware."""
import importlib.util
from pathlib import Path
from types import SimpleNamespace
import tempfile
import time
import unittest

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location('standard_rpc', ROOT / 'primitives/primitive-agilex-piper-arm-rbnx/piper_ctl/standard_rpc.py')
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)


class Adapter:
    frame = 'arm/base_link'
    active = None
    solver = SimpleNamespace(joint_bounds=[(-3, 3)] * 6)

    def __init__(self, path):
        self.config = dict(urdf_path=path, controlled_frame_id='link6')
        self.commands = []

    def native_move_pose(self, payload):
        self.commands.append(payload)
        return dict(run_id='motion-1', state='RUNNING')

    def native_motion_status(self, payload):
        return dict(state='RUNNING')

    def state_snapshot(self):
        return dict(joints_rad=[0] * 6, ctrl_mode=1, enabled=True, stationary=True,
                    faults=[], sampled_at_unix_s=time.time(),
                    pose=dict(position_m=[.2, 0, .2], quaternion_xyzw=[0, 1, 0, 0]))

    def _ik(self, pose, start):
        raise ValueError('UNREACHABLE_POSE: test target')


class StandardTests(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        path = Path(self.directory.name) / 'robot.urdf'
        path.write_text('<robot/>')
        self.adapter = Adapter(str(path))
        self.arm = module.StandardArm(self.adapter)
        self.args = dict(request_id='new-request', expected_instance_id=self.arm.instance,
            expected_configuration_revision=self.arm.revision, deadline_unix_s=time.time()+30,
            controlled_frame_id='link6', frame_id='arm/base_link', position_m=[.2,0,.2],
            quaternion_xyzw=[0,1,0,0], speed_scale=.1, path_type='CONTROLLER_PTP')

    def tearDown(self):
        self.directory.cleanup()

    def test_expired_or_changed_identity_does_not_dispatch(self):
        for change in (dict(deadline_unix_s=time.time()-1), dict(expected_instance_id='old'), dict(controlled_frame_id='wrong')):
            with self.assertRaises(ValueError):
                self.arm.move('move_pose', {**self.args, **change})
        self.assertEqual(self.adapter.commands, [])

    def test_retransmission_does_not_repeat_motion(self):
        first = self.arm.move('move_pose', self.args)
        second = self.arm.move('move_pose', self.args)
        self.assertEqual(first['run_id'], second['run_id'])
        self.assertEqual(len(self.adapter.commands), 1)
        with self.assertRaisesRegex(ValueError, 'REQUEST_ID_CONFLICT'):
            self.arm.move('move_pose', {**self.args, 'position_m': [.3,0,.2]})
        self.assertEqual(len(self.adapter.commands), 1)

    def test_unreachable_is_standard_no_ik_without_motion(self):
        with self.assertRaisesRegex(ValueError, '^NO_IK:'):
            self.arm.solve_ik(self.args)
        self.assertEqual(self.adapter.commands, [])

    def test_unknown_status_does_not_report_success(self):
        status = self.arm.status('move_pose', dict(request_id='unknown'))
        self.assertFalse(status['known'])
        self.assertEqual(status['outcome'], 'INDETERMINATE')

    def test_standard_grpc_round_trip(self):
        import piper_standard_pb2 as arm_pb2
        from google.protobuf.json_format import ParseDict
        endpoints = {}
        provider = SimpleNamespace(declare_grpc=lambda contract, endpoint, **kwargs: endpoints.update({contract: (endpoint, kwargs['method'])}))
        server = module.start(provider, self.adapter)
        self.addCleanup(lambda: server.stop(0).wait())
        endpoint, method = endpoints['robonix/primitive/arm/info']
        with module.grpc.insecure_channel(endpoint) as channel:
            info_call = channel.unary_unary(method, request_serializer=arm_pb2.GetArmInfo_Request.SerializeToString,
                                           response_deserializer=arm_pb2.GetArmInfo_Response.FromString)
            info = info_call(arm_pb2.GetArmInfo_Request(), timeout=2)
            self.assertTrue(info.ok, info.message)
            self.assertEqual(info.controlled_frame_id, 'link6')
            args = {**self.args, 'expected_instance_id': info.instance_id, 'expected_configuration_revision': info.configuration_revision}
            move_call = channel.unary_unary(endpoints['robonix/primitive/arm/move_pose'][1],
                request_serializer=arm_pb2.MovePose_Request.SerializeToString,
                response_deserializer=arm_pb2.MovePose_Response.FromString)
            for _ in range(2):
                result = move_call(ParseDict(args, arm_pb2.MovePose_Request()), timeout=2)
                self.assertTrue(result.ok, result.message)
                self.assertEqual(result.run_id, 'motion-1')
            self.assertEqual(len(self.adapter.commands), 1)


if __name__ == '__main__':
    unittest.main()
