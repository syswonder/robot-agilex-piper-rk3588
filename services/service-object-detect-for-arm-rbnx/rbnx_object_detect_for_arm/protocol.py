"""Convert backend measurements to the object_detect v2 wire format."""
from uuid import uuid4

import numpy as np
from scipy.spatial.transform import Rotation

from .geometry import detection_features


def invoke(component, tool, request):
    if tool == "verify":
        pose = request["tool_pose"]
        if pose["frame_id"] != component.workcell.frame:
            raise ValueError("FRAME_MISMATCH: expected tool pose in the workcell frame")
        offset = Rotation.from_quat(pose["quaternion_xyzw"]).apply(request["object_center_tool_m"])
        return component.verify({**request, "expected_position_m": (pose["position_m"] + offset).tolist()})
    result = component.detect({**request, "object_description": request["object_name"]})
    obs, detection = result["observation"], result["detection"]
    if obs["depth_valid"]:
        rgbd = obs["rgbd"]
        depth = rgbd["depth"]
        obs.update(camera_matrix=np.ravel(rgbd["intrinsics"]).tolist(),
                   base_from_camera=np.ravel(obs["T_base_camera"]).tolist(),
                   depth_encoding=depth["encoding"], depth_base64=depth["data"],
                   depth_stamp=depth["captured_at_unix_s"])
    features = detection_features(detection)
    kind = detection["grasp_geometry"]
    ambiguous = kind == "bbox"
    if kind == "flat_top":
        edges = np.linalg.norm(features - np.roll(features, 1, axis=0), axis=1)
        ambiguous = bool(edges.max() <= 1.12 * edges.min())
    detection.setdefault("bbox_xyxy", [*features.min(axis=0), *features.max(axis=0)])
    detection.update(detection_id=uuid4().hex, source=component.backend,
                     orientation_valid=not ambiguous, orientation_ambiguous=ambiguous,
                     position_valid="position_base_m" in detection)
    for field in ("top_corners_px", "side_points_px"):
        if field in detection:
            detection[field] = np.ravel(detection[field]).tolist()
    return {"observation": obs, "detections": [detection]}
