import unittest
import numpy as np


from rbnx_object_detect_for_arm.images import color_pixels, calibrated_image


class ColorTests(unittest.TestCase):
    def test_rgb_padding_and_channel_order(self):
        decoded = color_pixels(dict(encoding="rgb8", width=1, height=2, step=4,
                                       data=bytes([255, 0, 0, 123, 0, 255, 0, 234])))
        self.assertEqual(decoded.tolist(), [[[0, 0, 255]], [[0, 255, 0]]])

    def test_short_row_is_rejected(self):
        with self.assertRaisesRegex(ValueError, "INVALID_OBSERVATION"):
            color_pixels(dict(encoding="bgr8", width=5, height=1, step=5, data=b"12345"))

    def test_rectified_projection_and_big_endian_depth(self):
        from rbnx_object_detect_for_arm.rgbd import unpack_depth
        header = dict(frame_id="camera", stamp=dict(sec=123, nanosec=1))
        meta = dict(width=1, height=1, header=header)
        sample = dict(sensor_id="device", sample_id="one", calibration_revision="v",
                      age_s=.1, timestamp_uncertainty_s=.01, depth_valid=True,
                      camera_info=dict(**meta, k=[510,0,0,0,510,0,0,0,1],
                                       p=[600,0,0,0,0,600,0,0,0,0,1,0]),
                      images=dict(rgb=dict(**meta, encoding="mono8", step=1, data=[5]),
                                  depth=dict(**meta, encoding="32FC1", step=4, is_bigendian=1,
                                             data=np.asarray([.5], dtype=">f4").tobytes())))
        data = calibrated_image(sample, True)
        self.assertEqual(data["intrinsics"][0][0], 600)
        self.assertAlmostEqual(unpack_depth(data["depth"], [1, 1])[0,0], .5)
        sample["camera_info"]["p"][3] = 3.5
        with self.assertRaisesRegex(ValueError, "projection"):
            calibrated_image(sample, True)
