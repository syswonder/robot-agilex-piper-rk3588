"""Exact calibrated camera frames and interchangeable VLM / YOLO-OBB detectors."""

from __future__ import annotations

import base64
import json
import os
from pathlib import Path
import time

import cv2
import numpy as np
import requests

from .geometry import ordered_rectangle, pixel_pair, detection_features
from .rgbd import validate_rgbd
from .images import calibrated_image, color_pixels, timestamp


class Camera:
    def __init__(self, config, primitives):
        self.primitives = primitives
        self.max_age = config["camera_max_frame_age_s"]
        self.clock_skew = config.get("camera_clock_skew_tolerance_s", 0.5)
        if (
            isinstance(self.clock_skew, bool)
            or not isinstance(self.clock_skew, (int, float))
            or not 0 <= self.clock_skew <= 1
        ):
            raise ValueError(
                "INVALID_CONFIG: camera clock skew tolerance must be 0..1 s"
            )

    def capture(self, calibration, require_3d=False):
        started = time.monotonic()
        protocol = getattr(self.primitives, "camera_protocol", "standard")
        if protocol in ("snapshot", "snapshot_grpc", "ros2"):
            if require_3d:
                raise ValueError("MISSING_CAPABILITY: RGB-D requires registered camera/capture")
            source = self.primitives
            if protocol == "snapshot":
                raw = source.call("camera", "snapshot")["image"]
            elif protocol == "snapshot_grpc":
                raw = source.grpc_snapshot()
            else:
                raw = source.topic_snapshot("camera", "rgb", "sensor_msgs/msg/Image")
            if not source.optical_frame_id or raw["header"]["frame_id"] != source.optical_frame_id:
                raise ValueError("FRAME_MISMATCH: unexpected optical frame")
            captured = timestamp(raw["header"])
            data = dict(frame_id=str(captured), captured_at_unix_s=captured,
                        age_s=max(0., time.time()-captured), timestamp_uncertainty_s=0.,
                        camera_key=source.camera_revision, image=color_pixels(raw))
        elif protocol == "standard":
            sample = self.primitives.call("camera", "capture", require_depth=require_3d)
            data = calibrated_image(sample, require_3d)
            optical = getattr(self.primitives, "optical_frame_id", "")
            if isinstance(optical, str) and optical and sample["images"]["rgb"]["header"]["frame_id"] != optical:
                raise ValueError("FRAME_MISMATCH: unexpected optical frame")
        else:
            raise ValueError("INVALID_CONFIG: unsupported camera protocol")
        # Validate the actual frame, not metadata from a separate state query.
        age = data.get("age_s")
        if (
            isinstance(age, bool)
            or not isinstance(age, (int, float))
            or not np.isfinite(age)
            or age < 0
            or age + time.monotonic() - started > self.max_age
        ):
            raise ValueError("相机画面已过期或时间信息无效")
        if not data.get("camera_key") or data["camera_key"] != calibration.get("camera_key", calibration.get("revision")):
            raise ValueError("相机模式与标定不一致")
        image = data.get("image")
        if (
            image is None
            or [image.shape[1], image.shape[0]] != calibration["image_size"]
        ):
            raise ValueError("相机图像分辨率与标定不一致")
        stamp = data.get("captured_at_unix_s")
        if (
            not isinstance(stamp, (int, float))
            or isinstance(stamp, bool)
            or not np.isfinite(stamp)
        ):
            raise ValueError(
                "INVALID_OBSERVATION: camera capture timestamp is unavailable"
            )
        wall_age = time.time() - stamp
        source_uncertainty = data.get("timestamp_uncertainty_s", 0.)
        if (isinstance(source_uncertainty, bool) or not isinstance(source_uncertainty, (float,int))
                or not np.isfinite(source_uncertainty) or not 0 <= source_uncertainty <= 1):
            raise ValueError("INVALID_OBSERVATION: invalid capture clock uncertainty")
        uncertainty = max(self.clock_skew, source_uncertainty)
        if wall_age < -uncertainty:
            raise ValueError(
                f"CAMERA_CLOCK_SKEW: capture timestamp is {-wall_age:.3f} s ahead of "
                f"the consumer clock (allowed {uncertainty:.3f} s)"
            )
        if wall_age > self.max_age:
            raise ValueError("STALE_OBSERVATION: camera capture timestamp is stale")
        frame = dict(
            image=image,
            frame_id=data["frame_id"],
            camera_key=data["camera_key"],
            captured_at=stamp,
            capture_time_uncertainty_s=uncertainty,
        )
        if require_3d:
            frame["rgbd"] = validate_rgbd(data, frame, calibration)
            if calibration.get("camera_mount") == "wrist":
                from .rgbd import rigid_transform

                stamp = data.get("transform_stamp_unix_s", -1)
                if abs(stamp - frame["captured_at"]) > 0.03:
                    raise ValueError(
                        "STALE_TRANSFORM: wrist camera needs exposure-time extrinsics"
                    )
                t_base_tool = rigid_transform(data["T_base_tool"])
                frame["T_base_camera"] = (
                    t_base_tool @ rigid_transform(calibration["T_tool_camera"])
                ).tolist()
        return frame


def json_reply(text):
    text = text.strip()
    if text.startswith("```"):
        text = text.split("\n", 1)[1].rsplit("```", 1)[0].strip()
    result = json.loads(text)
    if not isinstance(result, dict) or not isinstance(result.get("found"), bool):
        raise ValueError("模型必须返回包含 found 布尔值的 JSON 对象")
    return result


def choose_detection(candidates, policy):
    if policy not in (
        "unique",
        "leftmost",
        "rightmost",
        "largest",
        "highest_confidence",
    ):
        raise ValueError("INVALID_CONFIG: unsupported target selection policy")
    if not candidates or (policy == "unique" and len(candidates) != 1):
        return {
            "found": False,
            "reason": f"Matched {len(candidates)} objects under {policy} selection",
        }
    if policy == "unique":
        return candidates[0]

    def key(item):
        points = detection_features({"grasp_geometry": "flat_top", **item})
        if policy == "leftmost":
            return float(points[:, 0].mean())
        if policy == "rightmost":
            return -float(points[:, 0].mean())
        if policy == "largest":
            return -abs(float(cv2.contourArea(points.astype(np.float32))))
        return -item["confidence"]

    return min(candidates, key=key)


class VlmDetector:
    def __init__(self, config):
        self.config = config

    def verify(self, frame, description):
        c = self.config
        url = (c.get("vlm_base_url") or os.environ.get("VLM_BASE_URL", "")).rstrip("/")
        model = c.get("vlm_model") or os.environ.get("VLM_MODEL", "")
        key = c.get("vlm_api_key") or os.environ.get("VLM_API_KEY", "")
        if not url or not model:
            raise ValueError(
                "MISSING_CAPABILITY: configure a VLM for planar visual hold verification"
            )
        if not url.endswith("/chat/completions"):
            url += "/chat/completions"
        response = requests.post(
            url,
            headers={"Authorization": f"Bearer {key}"},
            timeout=c.get("vlm_timeout_s", 30),
            json={
                "model": model,
                "temperature": 0,
                "messages": [
                    {
                        "role": "user",
                        "content": [
                            {
                                "type": "text",
                                "text": f"Inspect whether the robot end effector is actually holding {description!r}. "
                                'Return JSON only: {"held":true/false,"confidence":0.0}. Occluded or uncertain is held=false. '
                                "An object merely on the table or adjacent to the fingers does not count as held.",
                            },
                            {
                                "type": "image_url",
                                "image_url": {
                                    "url": "data:image/jpeg;base64,"
                                    + jpeg_payload(frame["image"])
                                },
                            },
                        ],
                    }
                ],
            },
        )
        response.raise_for_status()
        text = response.json()["choices"][0]["message"]["content"].strip()
        if text.startswith("```"):
            text = text.split("\n", 1)[1].rsplit("```", 1)[0]
        result = json.loads(text)
        confidence = result.get("confidence")
        if (
            type(result.get("held")) is not bool
            or type(confidence) not in (int, float)
            or not 0 <= confidence <= 1
        ):
            raise ValueError("INVALID_OBSERVATION: malformed visual verification")
        return {
            "verified": result["held"] and confidence >= 0.8,
            "confidence": confidence,
            "source": "vlm_visual_hold",
        }

    def detect(self, frame, description):
        c = self.config
        url = c.get("vlm_base_url") or os.environ.get("VLM_BASE_URL", "")
        model = c.get("vlm_model") or os.environ.get("VLM_MODEL", "")
        key = c.get("vlm_api_key") or os.environ.get("VLM_API_KEY", "")
        if not url or not model:
            raise ValueError("VLM 未配置：设置 VLM_BASE_URL / VLM_MODEL / VLM_API_KEY")
        endpoint = url.rstrip("/")
        if not endpoint.endswith("/chat/completions"):
            endpoint += "/chat/completions"
        height, width = frame["image"].shape[:2]
        prompt = (
            f"Locate exactly one object matching this description: {description!r}. "
            f"The supplied RGB image is {width} by {height} pixels. "
            "Return JSON only, with found, label, confidence, bbox_xyxy, and grasp_geometry. "
            "Use absolute pixels in the original image, not normalized coordinates. "
            'For a block with a visible flat rectangular top, use grasp_geometry="flat_top" '
            "and top_corners_px=[[x1,y1],[x2,y2],[x3,y3],[x4,y4]] in cyclic order on that face. "
            'For a curved body (e.g. a carrot or apple), use grasp_geometry="side_pair" '
            "and side_points_px=[[x1,y1],[x2,y2]]. Pick two visible opposite body edges at the same "
            "cross-section, with the segment approximately perpendicular to the local long axis when discernible. "
            "For a nearly round apple use a centered diameter across opposite sides of its body. "
            "Use a substantial section near the middle where both jaws have clearance. Avoid "
            "the narrow tip, stem, leaves, shadows and nearby objects. The midpoint is the "
            "gripper center and the line joining the points is the two-jaw closing direction. "
            "Do not invent flat corners for curved objects. Do not estimate height or depth. "
            "If absent, ambiguous, occluded at the grasp section, or reliable points cannot be determined, "
            'return {"found":false,"reason":"..."}.'
        )
        if c.get("vlm_bbox_only", False):
            prompt = (
                f"Locate exactly one {description!r} in this {width}x{height} RGB image. "
                'Return JSON with found, label, confidence, grasp_geometry="bbox", bbox_xyxy=[x0,y0,x1,y1] '
                "in absolute original pixels. Do not estimate pose or depth. Return found=false if absent or ambiguous."
            )
        if c.get("selection", "unique") != "unique":
            prompt += f" When multiple objects match, select only the {c['selection']} match instead of rejecting multiplicity."
        payload = dict(
            model=model,
            temperature=0,
            messages=[
                dict(
                    role="user",
                    content=[
                        dict(type="text", text=prompt),
                        dict(
                            type="image_url",
                            image_url=dict(
                                url="data:image/jpeg;base64,"
                                + jpeg_payload(frame["image"])
                            ),
                        ),
                    ],
                )
            ],
        )
        # No automatic replay of a failed model request; never log credentials.
        response = requests.post(
            endpoint,
            headers={"Authorization": "Bearer " + key},
            json=payload,
            timeout=c["vlm_timeout_s"],
        )
        if response.status_code != 200:
            raise ValueError(
                f"VLM 请求失败 HTTP {response.status_code}（未输出凭据或响应正文）"
            )
        body = response.json()
        content = body["choices"][0]["message"]["content"]
        if isinstance(content, list):
            content = "".join(v.get("text", "") for v in content if isinstance(v, dict))
        result = json_reply(content)
        if c.get("vlm_bbox_only", False) and result["found"]:
            result["grasp_geometry"] = "bbox"
        result["backend"] = "vlm"
        result["model"] = model
        return result


class YoloDetector:
    def __init__(self, config):
        self.config, self.model = config, None
        self.imgsz = config.get("yolo_imgsz", 1024)
        self.iou = config.get("yolo_iou", .45)
        if type(self.imgsz) is not int or not 32 <= self.imgsz <= 4096 or self.imgsz % 32:
            raise ValueError("yolo_imgsz must be a multiple of 32 in 32..4096")
        if isinstance(self.iou, bool) or not isinstance(self.iou, (float,int)) or not 0 < self.iou <= 1:
            raise ValueError("yolo_iou must be in (0,1]")
        self.aliases = json.loads(config.get("yolo_class_aliases_json", "{}"))
        if not isinstance(self.aliases, dict) or any(
            not isinstance(k, str) or not k or not (
                isinstance(v, str) and bool(v) or isinstance(v, list) and bool(v)
                and all(isinstance(item, str) and bool(item) for item in v)
            ) for k,v in self.aliases.items()
        ):
            raise ValueError("yolo_class_aliases_json must map descriptions to class names or nonempty name lists")
        self.roi = config.get("yolo_roi_px", [])
        if not isinstance(self.roi, list) or (self.roi and (len(self.roi) != 4 or any(type(v) is not int for v in self.roi))):
            raise ValueError("yolo_roi_px must be [] or integer [x0,y0,x1,y1]")

    def detect(self, frame, description):
        weights = Path(self.config["yolo_model_path"]).expanduser()
        if not self.config["yolo_model_path"] or not weights.is_file():
            raise ValueError(
                "YOLO 后端需要本地 YOLO-OBB 权重 yolo_model_path；不自动下载或退回其他后端"
            )
        image = frame["image"]
        height, width = image.shape[:2]
        x0, y0, x1, y1 = self.roi or [0,0,width,height]
        if not 0 <= x0 < x1 <= width or not 0 <= y0 < y1 <= height:
            raise ValueError("yolo_roi_px exceeds original frame")
        image = image[y0:y1,x0:x1]
        wanted = self.aliases.get(description, description)
        wanted = [wanted] if isinstance(wanted, str) else wanted
        if weights.suffix.lower() == ".onnx":
            if self.model is None:
                from .yolo_onnx import OnnxObb
                self.model = OnnxObb(weights, self.imgsz, self.iou)
            candidates = []
            for item in self.model.predict(image, self.config["min_confidence"]):
                if item["label"] not in wanted:
                    continue
                corners = np.asarray(item["top_corners_px"]) + [x0,y0]
                if (corners < 0).any() or (corners[:,0] >= width).any() or (corners[:,1] >= height).any():
                    continue
                candidates.append({**item,"found":True,"top_corners_px":corners.tolist(),"backend":"yolo","model":str(weights)})
            return choose_detection(candidates, self.config.get("selection", "unique"))
        if self.model is None:
            try:
                from ultralytics import YOLO
            except ImportError as error:
                raise ValueError(
                    "本技能环境未安装 ultralytics，请按 README 安装可选 YOLO 依赖"
                ) from error
            self.model = YOLO(str(weights))
        wanted = self.aliases.get(description, description)
        wanted = [wanted] if isinstance(wanted, str) else wanted
        result = self.model.predict(
            image, conf=self.config["min_confidence"], imgsz=self.imgsz, iou=self.iou, verbose=False
        )[0]
        if result.obb is None:
            candidates = []
            for box, score, cls in zip(
                result.boxes.xyxy.cpu().numpy(),
                result.boxes.conf.cpu().numpy(),
                result.boxes.cls.cpu().numpy(),
            ):
                label = str(result.names[int(cls)])
                if label in wanted:
                    candidates.append(
                        dict(
                            found=True,
                            label=label,
                            confidence=float(score),
                            grasp_geometry="bbox",
                            bbox_xyxy=(box + np.array([x0,y0,x0,y0])).tolist(),
                            backend="yolo",
                            model=str(weights),
                        )
                    )
            return choose_detection(candidates, self.config.get("selection", "unique"))
        candidates = []
        for corners, score, cls in zip(
            result.obb.xyxyxyxy.cpu().numpy(),
            result.obb.conf.cpu().numpy(),
            result.obb.cls.cpu().numpy(),
        ):
            label = str(result.names[int(cls)])
            if label in wanted:
                candidates.append(
                    dict(
                        found=True,
                        label=label,
                        confidence=float(score),
                        top_corners_px=(corners + np.array([x0,y0])).tolist(),
                        backend="yolo",
                        model=str(weights),
                    )
                )
        return choose_detection(candidates, self.config.get("selection", "unique"))


class ColorDetector:
    """Configured HSV segmentation for controlled scenes with colored targets."""

    def __init__(self, config):
        self.targets = config["color_targets"]
        self.selection = config.get("selection", "unique")

    def detect(self, frame, description):
        name = description.strip().casefold()
        target = next(
            (
                value
                for value in self.targets
                if name in {alias.casefold() for alias in value["aliases"]}
            ),
            None,
        )
        if target is None:
            return {
                "found": False,
                "reason": "Choose a configured color target",
                "backend": "color",
            }
        hsv = cv2.cvtColor(frame["image"], cv2.COLOR_BGR2HSV)
        mask = np.zeros(hsv.shape[:2], np.uint8)
        for low, high in target["hsv"]:
            mask |= cv2.inRange(hsv, tuple(low), tuple(high))
        roi = target.get("roi_px")
        if roi:
            x0, y0, x1, y1 = roi
            cropped = np.zeros_like(mask)
            cropped[y0:y1, x0:x1] = mask[y0:y1, x0:x1]
            mask = cropped
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        candidates = [
            c for c in contours if cv2.contourArea(c) >= target.get("min_area_px", 40)
        ]
        detections = [
            {
                "found": True,
                "label": target["aliases"][0],
                "confidence": 1.0,
                "grasp_geometry": "flat_top",
                "top_corners_px": cv2.boxPoints(cv2.minAreaRect(contour)).tolist(),
                "backend": "color",
            }
            for contour in candidates
        ]
        return choose_detection(detections, self.selection)


def validate_detection(detection, frame, min_confidence):
    if not detection.get("found"):
        raise ValueError(
            "TARGET_NOT_FOUND: 未找到唯一且可定位的目标："
            + str(detection.get("reason", "not found"))
        )
    confidence = detection.get("confidence")
    if (
        isinstance(confidence, bool)
        or not isinstance(confidence, (int, float))
        or not np.isfinite(confidence)
        or not min_confidence <= confidence <= 1
    ):
        raise ValueError("目标置信度不足或格式无效")
    height, width = frame["image"].shape[:2]
    geometry = detection.get("grasp_geometry", "flat_top")
    if geometry == "bbox":
        from .geometry import finite_vector

        box = finite_vector(detection["bbox_xyxy"], 4, "bbox")
        x0, y0, x1, y1 = box
        if (
            not 0 <= x0 < x1 < width
            or not 0 <= y0 < y1 < height
            or min(x1 - x0, y1 - y0) < 2
        ):
            raise ValueError("INVALID_OBSERVATION: invalid bounding box")
        return {**detection, "grasp_geometry": "bbox", "bbox_xyxy": box.tolist()}
    if geometry == "side_pair":
        points = pixel_pair(detection.get("side_points_px"), width, height)
        return {
            **detection,
            "grasp_geometry": geometry,
            "side_points_px": points.tolist(),
        }
    if geometry != "flat_top":
        raise ValueError("不支持的识别抓取几何类型")
    corners = ordered_rectangle(detection.get("top_corners_px"), width, height)
    return {**detection, "grasp_geometry": geometry, "top_corners_px": corners.tolist()}


def jpeg_payload(image):
    ok, encoded = cv2.imencode(".jpg", image)
    if not ok:
        raise ValueError("INVALID_OBSERVATION: cannot encode VLM input")
    return base64.b64encode(encoded).decode("ascii")
