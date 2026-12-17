# Orbbec calibrated camera primitive

Package `robonix.primitive.orbbec.dabai_dcw.camera.piper_rk3588`, version 0.2.0.
The existing Orbbec ROS driver publishes `robonix/primitive/camera/rgb`, `depth`
and `camera_info`. The pinned SDK supplies the shared lifecycle.

The generic detector uses **`robonix/primitive/camera/capture` over MCP**. It returns
calibrated RGB pixels, CameraInfo on the same pixel grid, source exposure time,
sensor/sample identity, calibration revision and bounded acquisition uncertainty.
It never retimestamps an old frame as fresh. Compatibility snapshot tools remain
for diagnostics, but capture is the default deployed detector binding.

Set `serial_number`, launch file, resolution and `pick_intrinsics_path` in the
private deployment manifest. The calibration JSON must have `accepted=true`,
a matching `image_size`, `camera_key`, `camera_matrix` and `dist_coeffs`. Relative
paths require `ROBONIX_PICK_CONFIG_ROOT`. Explicit `pick_camera_matrix`,
`pick_dist_coeffs` and `pick_camera_key` configuration is also supported.

Pixels are undistorted once using those intrinsics. Changed CameraInfo, resolution
or stale exposure feedback is rejected. This planar deployment does not supply
validated exposure-time depth extrinsics: `capture(require_depth=true)` fails
explicitly, even when a separate ROS depth stream is enabled.

Build: `bash scripts/build.sh` inside the documented ROS 2 Humble container.
Colcon builds the camera driver. A system-Python 3.10 virtualenv installs the
matching SDK and generates the committed camera IDL, without private runtime
folders or manually copied virtualenvs. No camera stream or robot motion is
started during the offline tests.
