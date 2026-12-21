"""Check the primitive's standard sample is accepted by the unchanged detector."""
import base64
from pathlib import Path
import sys
import time
from types import SimpleNamespace
import unittest
import tempfile
import json
import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / 'primitives/primitive-orbbec-dabai_dcw-camera-rbnx'),
               str(ROOT / 'rbnx-boot/cache/service-object-detect-for-arm-rbnx')]
from orbbec_camera import pick_camera
from rbnx_object_detect_for_arm.images import calibrated_image


class CameraTests(unittest.TestCase):
    def test_local_intrinsics_require_accepted_matching_calibration(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'calibration.json'
            cal = dict(accepted=False, image_size=[128, 72], camera_key='left-calibrated',
                       camera_matrix=[[60,0,64],[0,60,36],[0,0,1]], dist_coeffs=[0]*5)
            path.write_text(json.dumps(cal))
            config = dict(pick_intrinsics_path=str(path), color_width=128, color_height=72)
            with self.assertRaisesRegex(ValueError, 'CALIBRATION_NOT_ACCEPTED'):
                pick_camera.snapshot_config(config)
            cal['accepted'] = True
            path.write_text(json.dumps(cal))
            self.assertEqual(pick_camera.snapshot_config(config)['pick_camera_key'], 'left-calibrated')
            config['color_width'] = 256
            with self.assertRaisesRegex(ValueError, 'CALIBRATION_MISMATCH'):
                pick_camera.snapshot_config(config)

    def setUp(self):
        image = np.full((72, 128, 3), 100, np.uint8)
        _, jpeg = cv2.imencode('.jpg', image)
        self.sample = dict(jpeg_base64=base64.b64encode(jpeg).decode(), captured_at_unix_s=time.time(),
            frame_id='camera_color_optical_frame', image_size=[128, 72], camera_key='left-calibrated')
        self.previous = pick_camera._node
        pick_camera._node = SimpleNamespace(snapshot=lambda: self.sample, config=dict(serial_number='test-camera-001'),
            audit=lambda frame: None,
            K=np.array([[60.,0.,64.],[0.,60.,36.],[0.,0.,1.]]))

    def tearDown(self):
        pick_camera._node = self.previous

    def test_upstream_accepts_original_timestamp_and_calibration(self):
        response = pick_camera.capture()
        self.assertTrue(response['ok'], response['message'])
        result = calibrated_image(response, False)
        self.assertEqual(result['image'].shape, (72,128,3))
        self.assertAlmostEqual(result['captured_at_unix_s'], self.sample['captured_at_unix_s'], places=6)
        self.assertEqual(result['camera_key'], 'left-calibrated')
        self.assertEqual(response['sensor_id'], 'test-camera-001')

    def test_missing_depth_is_explicitly_rejected(self):
        response = pick_camera.capture(require_depth=True)
        self.assertFalse(response['ok'])
        self.assertIn('MISSING_CAPABILITY', response['message'])


    def test_audit_preserves_exact_exposure_without_payload_in_metadata(self):
        with tempfile.TemporaryDirectory() as directory:
            node = SimpleNamespace(config=dict(serial_number='test-camera', pick_audit_dir=directory))
            pick_camera.SnapshotNode.audit(node, self.sample)
            saved = list(Path(directory).glob('*.jpg'))
            self.assertEqual(len(saved), 1)
            self.assertEqual(saved[0].read_bytes(), base64.b64decode(self.sample['jpeg_base64']))
            metadata = json.loads(saved[0].with_suffix('.json').read_text())
            self.assertEqual(metadata['captured_at_unix_s'], self.sample['captured_at_unix_s'])
            self.assertNotIn('jpeg_base64', metadata)
            pick_camera.SnapshotNode.audit(node, self.sample)
            self.assertEqual(len(list(Path(directory).glob('*.jpg'))), 1)


if __name__ == '__main__':
    unittest.main()
