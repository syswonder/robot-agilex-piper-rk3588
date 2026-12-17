# Piper standard arm and gripper primitive

Package `robonix.primitive.agilex.piper.arm.piper_rk3588`, version 0.2.0.
One SDK connection owns the serial-bound Piper arm and gripper. The start entry
is `piper_ctl.pick_provider`; it does not launch a ROS arm controller or subscribe
to joint commands. The shared lifecycle is supplied by the pinned Robonix SDK.

| Standard contract suffix | Transport | Behavior |
| --- | --- | --- |
| `arm/info`, `arm/get_state` | gRPC | Identity/model revision and fresh measured state |
| `arm/enable`, `arm/stop` | gRPC | Checked enabling; stop and stationary feedback |
| `arm/solve_ik` | gRPC | Vendor URDF IK, no actuator command |
| `arm/move_pose`, `arm/move_joints` | gRPC | Request identity, deadlines and asynchronous motion |
| `arm/move_pose/status`, `arm/move_joints/status` | gRPC | Confirmed operation status |
| `arm/move_pose/cancel`, `arm/move_joints/cancel` | gRPC | Cancel only the matching active motion |
| `gripper/get_state` | gRPC | Timestamped contact, opening and motion state |
| `gripper/info`, `gripper/grip`, `gripper/open` | MCP | Generic skill's end-effector interface |
| `arm/joint_states` | ROS 2 | Measured six-joint feedback on `/arm/joint_states_single` for TF |

All IDs above start with `robonix/primitive/`. Legacy MCP snapshots/checks remain
available for diagnostics; the generic manipulation service uses the standard RPCs.
`capabilities/lib/piper_standard` owns the wire-compatible IDL; build regenerates
`piper_standard_pb2`, so no manual proto compilation or copied build tree is needed.

`can_usb_serial` selects the exact USB-CAN device and refuses a fallback when it
is missing. Configure CAN at 1 Mbps before boot. Startup calls
`ConnectPort(piper_init=False)` and does not enable motors or clear emergency stop.
URDF, base/controlled frames, workspace, speed ceiling and feedback age are
explicit deployment configuration. The default controlled frame is `link6`.

The primitive validates target bounds and IK and streams linear-path joint
waypoints without waiting for a full stop at every sample. Each move sets mode
and speed once. Feedback wakes arrival checks, and successful identical target
and seed IK results are cached within the model's lifetime. Only fresh stationary
feedback within the existing arrival tolerance completes a motion. This is
endpoint/sample validation, not collision-checked or cross-stage trajectory planning.

A fully open stationary enabled gripper is empty. A close command with measured
opening/effort can confirm holding. After restart, partly closed contact is
unknown; it must not be reported empty solely because there is no remembered
close command. Faults, stale state and moving/unknown contact remain explicit.

Build: `bash scripts/build.sh` in the documented ROS container. Dependencies are
installed into a system-Python 3.10 venv; no host-specific `migration/deps` is used.
Tests live at the body root. The IK helper retains its original MulanPSL-2.0
license; the underlying primitive/driver retains Apache-2.0 notices.
