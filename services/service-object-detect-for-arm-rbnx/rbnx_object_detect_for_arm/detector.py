import time
from uuid import uuid4
import numpy as np
from .scene import Workcell, bounded, path
from .vision import Camera, ColorDetector, VlmDetector, YoloDetector, validate_detection
from .rgbd import backproject, unpack_depth, rigid_transform
from .geometry import detection_features
from .contracts import SCHEMA_VERSION


class ObjectDetectionForArm:
    def __init__(self, config, client):
        self.workcell = Workcell(config)
        self.camera = Camera(
            {
                "camera_max_frame_age_s": bounded(
                    config["max_frame_age_s"], 0.1, 10, "max frame age"
                ),
                "camera_clock_skew_tolerance_s": bounded(
                    config.get("clock_skew_tolerance_s", 0.5),
                    0,
                    1,
                    "clock skew tolerance",
                ),
            },
            client,
        )
        self.minimum = bounded(config["min_confidence"], 0, 1, "min_confidence")
        self.camera_id = config["camera_provider_id"]
        backend = self.backend = config["backend"]
        if backend == "vlm":
            self.detector = VlmDetector(config)
        elif backend == "color":
            self.detector = ColorDetector(config)
        elif backend == "yolo":
            weights = config.get("yolo_model_path")
            if not weights:
                raise ValueError("YOLO-OBB model path is required")
            self.detector = YoloDetector(
                {**config, "yolo_model_path": str(path(weights))}
            )
        else:
            raise ValueError(f"Unknown detection backend: {backend}")

    def detect(self, request):
        workcell = self.workcell.calibrated(request)
        require_3d = request.get("require_3d", False)
        if require_3d and not workcell.depth_calibrated:
            raise ValueError(
                "CALIBRATION_MISMATCH: depth grasp requires camera-to-base extrinsics"
            )
        earliest = request.get("not_before", 0)
        deadline = time.monotonic() + self.camera.max_age + self.camera.clock_skew
        while True:
            frame = self.camera.capture(workcell.calibration, require_3d)
            # A worker clock can be slightly ahead of the consumer. Require the
            # earliest possible capture time to follow actual arm arrival.
            if frame["captured_at"] - frame["capture_time_uncertainty_s"] >= earliest:
                break
            if time.monotonic() >= deadline:
                raise ValueError(
                    "STALE_OBSERVATION: camera did not provide a new frame"
                )
            time.sleep(0.12)
        detection = validate_detection(
            self.detector.detect(frame, request["object_description"]),
            frame,
            self.minimum,
        )
        observation = {
            "observation_id": uuid4().hex,
            "frame_id": frame["frame_id"],
            "camera_provider_id": self.camera_id,
            "camera_key": frame["camera_key"],
            "calibration_id": workcell.calibration_id,
            "capture_stamp": frame["captured_at"],
            "capture_time_uncertainty_s": frame["capture_time_uncertainty_s"],
            "image_size": workcell.calibration["image_size"],
            "depth_valid": require_3d,
        }
        if require_3d:
            observation["rgbd"] = frame["rgbd"]
            transform = frame.get(
                "T_base_camera", workcell.calibration.get("T_base_camera")
            )
            observation["T_base_camera"] = rigid_transform(transform).tolist()
            points = detection_features(detection)
            center = np.asarray(points).mean(axis=0)
            x, y = np.rint(center).astype(int)
            depth = unpack_depth(frame["rgbd"]["depth"], observation["image_size"])
            patch = depth[max(0, y - 2) : y + 3, max(0, x - 2) : x + 3]
            valid = np.isfinite(patch) & (patch > 0)
            if valid.mean() < 0.7:
                raise ValueError("INVALID_DEPTH: unmeasured object center")
            camera_point = backproject(
                [center], [float(np.median(patch[valid]))], frame["rgbd"]["intrinsics"]
            )[0]
            t = np.asarray(observation["T_base_camera"])
            detection["position_base_m"] = (
                t[:3, :3] @ camera_point + t[:3, 3]
            ).tolist()
            detection["position_frame_id"] = workcell.frame
        return {
            "schema_version": SCHEMA_VERSION,
            "observation": observation,
            "detection": detection,
        }

    def verify(self, request):
        workcell = self.workcell.calibrated(request)
        if not workcell.depth_calibrated:
            if not hasattr(self.detector, "verify"):
                raise ValueError(
                    "MISSING_CAPABILITY: planar visual hold verification requires VLM"
                )
            frame = self.camera.capture(workcell.calibration)
            return {
                **self.detector.verify(frame, request["object_description"]),
                "frame_id": frame["frame_id"],
            }
        detected = self.detect(
            {**request, "not_before": time.time(), "require_3d": True}
        )
        actual = detected["detection"]["position_base_m"]
        distance = float(
            np.linalg.norm(np.asarray(actual) - request["expected_position_m"])
        )
        tolerance = bounded(
            request.get("tolerance_m", 0.04), 0.001, 0.15, "verification tolerance"
        )
        return {
            "verified": distance <= tolerance,
            "distance_m": distance,
            "observation_id": detected["observation"]["observation_id"],
            "source": "rgbd_object_position",
        }
