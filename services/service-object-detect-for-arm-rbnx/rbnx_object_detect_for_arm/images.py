"""Read calibrated camera/RGBD and sensor_msgs/Image samples."""
import base64
import math
import zlib

import cv2
import numpy as np


def rows(image, pixel_bytes):
    w, h, step = image["width"], image["height"], image["step"]
    if not all(type(v) is int for v in (w, h, step)):
        raise ValueError("INVALID_OBSERVATION: noninteger image dimensions")
    row = w * pixel_bytes
    if w <= 0 or h <= 0 or step < row or step * h > 32_000_000:
        raise ValueError("INVALID_OBSERVATION: invalid image dimensions")
    data = image["data"]
    if isinstance(data, str):
        if len(data) > 4*((step*h+2)//3):
            raise ValueError("INVALID_OBSERVATION: oversized image buffer")
        data = base64.b64decode(data, validate=True)
    else:
        if not isinstance(data, (list, bytes, bytearray, memoryview)) or len(data) != step*h:
            raise ValueError("INVALID_OBSERVATION: unexpected image buffer")
        data = bytes(data)
    if len(data) != step*h:
        raise ValueError("INVALID_OBSERVATION: incorrect image buffer length")
    return np.frombuffer(data, np.uint8).reshape(h, step)[:, :row]


def color_pixels(image):
    encoding = image["encoding"]
    if encoding not in ("rgb8", "bgr8", "mono8"):
        raise ValueError("UNSUPPORTED: expected rgb8, bgr8 or mono8")
    if encoding == "mono8":
        return cv2.cvtColor(rows(image, 1), cv2.COLOR_GRAY2BGR)
    pixels = rows(image, 3).reshape(image["height"], image["width"], 3)
    return cv2.cvtColor(pixels, cv2.COLOR_RGB2BGR) if encoding == "rgb8" else pixels


def timestamp(header):
    stamp = header["stamp"]
    if (not header["frame_id"] or type(stamp["sec"]) is not int or type(stamp["nanosec"]) is not int
            or not 0 <= stamp["nanosec"] < 10**9 or stamp["sec"] <= 0):
        raise ValueError("INVALID_OBSERVATION: invalid optical frame or timestamp")
    return stamp["sec"] + stamp["nanosec"] / 1e9


def calibrated_image(sample, require_depth):
    rgb = sample["images"]["rgb"]
    info = sample["camera_info"]
    if not sample["sensor_id"] or not sample["sample_id"] or not sample["calibration_revision"]:
        raise ValueError("INVALID_OBSERVATION: missing camera or sample identity")
    fields = ("header", "width", "height")
    if any(info[key] != rgb[key] for key in fields):
        raise ValueError("FRAME_MISMATCH: calibration does not describe this color image")
    stamp = timestamp(rgb["header"])
    k = info["k"]
    if len(k) != 9 or not all(map(math.isfinite, k)) or k[0] <= 0 or k[4] <= 0 or k[8] != 1:
        raise ValueError("INVALID_OBSERVATION: invalid camera intrinsics")
    # P describes rectified pixels. K can describe a different (raw) pixel grid.
    projection = info.get("p", [])
    if projection and any(projection):
        if len(projection) != 12 or not all(map(math.isfinite, projection)):
            raise ValueError("INVALID_OBSERVATION: invalid projection matrix")
        matrix = np.asarray(projection).reshape(3, 4)
        if require_depth and np.any(matrix[:, 3]):
            raise ValueError("INVALID_OBSERVATION: depth needs a centered optical projection")
        k = matrix[:, :3].ravel().tolist()
        if k[0] <= 0 or k[4] <= 0 or k[6:] != [0, 0, 1]:
            raise ValueError("INVALID_OBSERVATION: invalid rectified intrinsics")
    data = dict(camera_key=sample["calibration_revision"], frame_id=sample["sample_id"],
                captured_at_unix_s=stamp, age_s=sample["age_s"],
                timestamp_uncertainty_s=sample["timestamp_uncertainty_s"],
                image=color_pixels(rgb))
    if require_depth:
        depth = sample["images"]["depth"]
        if not sample["depth_valid"] or depth["encoding"] != "32FC1":
            raise ValueError("INVALID_DEPTH: expected registered depth in metres")
        if any(depth[key] != rgb[key] for key in fields):
            raise ValueError("FRAME_MISMATCH: depth and color headers or sizes differ")
        buf = rows(depth, 4).copy()
        if depth["is_bigendian"] not in (0, 1):
            raise ValueError("INVALID_DEPTH: invalid byte order")
        if depth["is_bigendian"]:
            buf = buf.view(">f4").astype("<f4")
        encoded = base64.b64encode(zlib.compress(buf.tobytes())).decode("ascii")
        data.update(intrinsics=np.asarray(k).reshape(3, 3).tolist(),
                    processing="rectified_color_optical_z",
                    depth=dict(frame_id=sample["sample_id"], captured_at_unix_s=stamp,
                               encoding="zlib-f32le", unit="m", aligned_to="color", data=encoded))
    return data
