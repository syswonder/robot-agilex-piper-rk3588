"""Deployment assets, with a reader for the existing tabletop calibration."""

import hashlib
import json
import math
import os
from copy import copy
from pathlib import Path

from .wire import load_yaml
from .rgbd import camera_matrix, rigid_transform


def path(name):
    value = Path(name)
    if value.is_absolute():
        return value
    explicit = os.environ.get("ROBONIX_PICK_CONFIG_ROOT")
    if explicit:
        return Path(explicit) / value
    # Soma starts on-demand skills from the package directory. Its deployment
    # log directory still identifies the owning manifest; never use package CWD
    # as an implicit source of another robot's calibration.
    for variable in ("SCRIBE_LOG_DIR", "RBNX_INVOCATION_CWD"):
        location = os.environ.get(variable)
        if location:
            location = Path(location).resolve()
            for candidate in (location, *location.parents):
                if (candidate / "robonix_manifest.yaml").is_file():
                    return candidate / value
    raise ValueError(
        "INVALID_CONFIG: set ROBONIX_PICK_CONFIG_ROOT to the deployment directory"
    )


def bounded(number, lower, upper, field):
    if (
        isinstance(number, bool)
        or not isinstance(number, (float, int))
        or not lower <= number <= upper
    ):
        raise ValueError(f"{field} must be in [{lower}, {upper}]")
    return number


class Workcell:
    def __init__(self, config):
        self.config = load_yaml(path(config["workcell_path"]))
        # Pin the calibration set for the lifetime of this deployment.
        files = [self.config["calibration_path"]] if "calibration_path" in self.config else []
        files.extend(self.config.get("calibrations", {}).values())
        self.calibration_files = {name: path(name).read_bytes() for name in sorted(set(files))}
        self.frame = self.config["frame_id"]
        self._load_calibration(self.config["calibration_path"])

    def _load_calibration(self, filename):
        calibration_bytes = self.calibration_files[filename]
        self.calibration = json.loads(calibration_bytes)
        self.calibration_id = hashlib.sha256(calibration_bytes).hexdigest()
        cal = self.calibration
        frame_matches = (
            cal["frame_id"] == self.frame
            if "frame_id" in cal
            else cal.get("frames") == {"user": 0, "tool": 0} and self.frame == "base"
        )
        if cal.get("accepted") is not True or not frame_matches:
            raise ValueError("Expected an accepted calibration in the configured frame")
        self.depth_calibrated = cal.get("format") == "rgbd-extrinsics-v1"
        if self.depth_calibrated:
            if cal.get("camera_mount") not in ("fixed", "wrist") or cal["units"] != {
                "robot": "m",
                "pixel": "px",
            }:
                raise ValueError(
                    "RGB-D requires fixed or wrist camera extrinsics in meters"
                )
            camera_matrix(cal["intrinsics"])
            rigid_transform(
                cal["T_base_camera"]
                if cal["camera_mount"] == "fixed"
                else cal["T_tool_camera"]
            )
        size = cal.get("image_size", [])
        if (len(size) != 2 or any(type(v) is not int or v <= 0 for v in size)
                or not cal.get("camera_key", cal.get("revision"))):
            raise ValueError("Expected calibrated image_size and camera identity")

    def calibrated(self, profile):
        result = copy(self)
        key = profile.get("calibration", "default")
        filename = self.config.get("calibrations", {}).get(key)
        if filename:
            result._load_calibration(filename)
        elif key != "default":
            raise ValueError(f"INVALID_CONFIG: unknown calibration {key}")
        return result
