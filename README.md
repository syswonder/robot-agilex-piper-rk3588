# AgileX Piper + Orbbec on RK3588

Whole-robot package **`robonix.robot.agilex.piper_rk3588`**, version **0.3.2**.
Piper and Orbbec expose standard primitives to the unmodified generic detection,
grasp-planning, manipulation and pick packages.

The old vertical-grasp skill and its object-detect, grasp-pose and roboarm-ik
services are removed. IK and device-specific execution belong to the Piper
primitive. One SDK connection owns the arm and gripper; no second ROS arm
controller runs alongside it.

| Provider | Source | Role |
| --- | --- | --- |
| `orbbec_camera` | `primitives/primitive-orbbec-dabai_dcw-camera-rbnx` | ROS images/intrinsics and calibrated `camera/capture` |
| `piper_ctl` | `primitives/primitive-agilex-piper-arm-rbnx` | Standard arm RPCs, gripper commands/feedback and measured ROS joints |
| `piper_description` | bundled description | URDF and measured joint-driven TF |
| `object_detect_for_arm` | [upstream](https://github.com/syswonder/service-object-detect-for-arm-rbnx) | Fresh target observation |
| `grasp_planning` | [upstream](https://github.com/syswonder/service-grasp-planning-rbnx) | Calibrated grasp recipe |
| `arm_manipulation` | [upstream](https://github.com/syswonder/service-arm-manipulation-rbnx) | Planning, execution and measured arrival |
| `pick` | [upstream](https://github.com/syswonder/skill-pick-rbnx) | Observe, detect, plan, grasp, retreat and verify |
| `speech`, `audio_mic`, `audio_client_bridge` | retained voice packages | Optional operator voice interface |

Like the [Nova2 manifest](https://github.com/syswonder/robot-dobot-nova2/blob/main/robonix_manifest.yaml),
the four generic packages use `url` + `branch` remote dependencies. Robonix fetches
the original repositories into `rbnx-boot/cache/`; their source is not copied into
this body repository. `branch: main` keeps the latest upstream fixes requested for
this deployment; Nova2 currently uses the older `v0.2.0` tags.
[catalog/upstream-lock.json](catalog/upstream-lock.json) records the tested commits,
not an enforced runtime commit pin. Fresh fetches of `main` may resolve newer code. The [Piper URDF](urdf/piper.urdf), [body description](soma.yaml)
and [root manifest](robonix_manifest.yaml) remain the whole-robot entry points.

## Install and build

Requires an RK3588 Linux AArch64 host, Docker, Git, a Piper USB-CAN interface at
1 Mbps, an Orbbec camera and network access. ROS 2 Humble and the build toolchain
run inside the container. The default detector uses an image-capable
OpenAI-compatible endpoint; Pilot can use a separate endpoint.

```bash
git clone https://github.com/syswonder/robot-agilex-piper-rk3588.git
cd robot-agilex-piper-rk3588
git clone https://github.com/syswonder/robonix.git vendor/robonix
git -C vendor/robonix checkout 9796350b65d4539378bdd0f4480f32096d335c36
git -C vendor/robonix submodule update --init --recursive
cp robonix_manifest.yaml robonix_manifest.local.yaml
for name in calibration observation_pose place_locations; do
    cp "config/manipulation/$name.example.json" "config/manipulation/$name.local.json"
done
chmod 600 robonix_manifest.local.yaml config/manipulation/*.local.json
```

Follow [vendor/PINS.md](vendor/PINS.md) and rebuild the image when changing the
runtime pin. The old runtime is incompatible with the standard lifecycle.

Configure the private manifest and JSON files before boot:

- Set the arm's `can_usb_serial` and camera's `serial_number` to the intended
  physical pair. A missing configured USB-CAN serial never falls back to another
  arm. Bring CAN up at 1 Mbps through the host's normal device setup.
- Complete camera and hand-eye calibration for this installation. Record
  intrinsics, distortion, image size/key, mapping, grasp height and measured
  error in `calibration.local.json`. Mark `accepted=true` only after validation.
  The example is unaccepted and contains no usable matrix.
- Teach the observation target as six `joints_rad` with matching `joint_names`
  in `observation_pose.local.json`. Do not copy another arm's pose. `ready` is
  the only default named pose.
- Set `${VLM_BASE_URL}`, `${VLM_API_KEY}` and `${VLM_MODEL}` in the private
  manifest or container environment, as in Nova2. The default detector needs an
  image-capable model. Pilot and detector may use separate endpoints by editing
  the private manifest.
- Leave `place_locations.local.json` as `{}` for grasp-and-hold, or configure
  destinations using the generic skill's documentation.

```bash
bash build.sh
bash start.sh
```

`start.sh` validates local configuration before starting the stack. Primitives
install their dependencies and generate interfaces during build; no `migration/`
directory, copied virtualenv or manually generated proto is needed. The camera
ROS driver uses colcon, and ROS-linked primitive code uses a system-Python 3.10
virtualenv. Generic services and skill use their original build scripts.

## Motion preparation and pixel grounding

Nearby Cartesian IK uses bounded local continuation with analytic Jacobians and
independent reference-FK validation. The geometric tabletop profile uses observed
closing direction and width. An optional deployment adapter grounds explicitly
configured colored fixtures in actual pixels after VLM identity confirmation.
See [configuration, tests and measured limits](docs/PICK_GROUNDING_AND_MOTION.md).
The generic skill and services remain original remote dependencies.

## Grasp behavior

The default `tabletop` profile moves to the taught `ready` pose **before each
fresh detection**, then grasps and holds. It does not automatically place or
return home. `execution.auto_enable_arm` defaults to false; enable the arm
through the site's normal operating procedure or explicitly opt in locally.

Read `destinations` for fresh request IDs and the selected profile's policy.
Use generic `pick` for a new grasp, `home(pose_name="ready")` for empty-tool return,
and `place` with a configured destination and a confirmed held object. The old
`grab`, `demo`, `put_down` and `put_in_box` endpoints are gone; `completion_mode`
is not a pick argument.

Manual opening is reconciled from fresh standard empty-tool feedback at the
next pick/home precheck. Unknown contact or motion remains an error. A partly
closed gripper after a primitive restart is reported as unknown, not empty.

The native pose backend checks IK endpoints and the primitive samples Cartesian
segments. It does **not** claim collision-checked planning or cross-stage
blending. Mode/speed are set once per primitive move; fresh feedback wakes
arrival checks, and identical validated IK inputs can be reused. Close-before-lift
and measured stationary arrival remain required. Gripper verification confirms
contact, not object identity or installation-specific positioning accuracy.

RK3588 NPU assets under `yolo_npu/` remain for separate use. This manifest's
generic detector defaults to VLM and does not call the legacy NPU HTTP pipeline.
Optional voice setup remains in [host-services](host-services/README.md).

## Validate and publish

```bash
python scripts/check_standard_deployment.py
python scripts/catalog_common.py
python scripts/export_package_submission.py
```

For strict Hub/Catalog validation and tests, see
[docs/PACKAGE_SUBMISSION.md](docs/PACKAGE_SUBMISSION.md). CI checks the source
inventory using pinned runtime contracts. Private configuration, serials,
calibration, keys, journals, build outputs and virtualenvs are excluded.

The existing [Hub entry](https://hub.robonix.ai/package/robonix.robot.agilex.piper_rk3588)
keeps the same package identity and source repository. A source PR does not
publish a Hub version: merge and successful catalog synchronization are required.
Clean builds and offline tests do not establish physical grasp success.
