# Package upstreams

The four generic manipulation packages are vendored without source changes.
`catalog/upstream-lock.json` records the source repository and full commit for each.
Their original package names, provider IDs, contracts and licenses are preserved.
They are included as whole-robot dependencies, not submitted as new standalone packages.

The Piper and Orbbec primitives retain their `.piper_rk3588` package identities and
contain this deployment's standard interface adaptations. Piper owns one SDK/CAN
connection, typed arm/gripper RPCs, measured joint feedback and vendor-specific IK.
Orbbec retains the ROS driver and provides calibrated camera/capture from local intrinsics.

The description, microphone, audio bridge and speech packages remain from the
existing body repository. Speech now installs the SDK selected by the pinned runtime.
The legacy object-detect, grasp-pose, roboarm-ik services and vertical-grasp skill
have been removed from this deployment.

Runtime pin: `vendor/PINS.md`. Source inventory: `catalog/publication.json`.
Site calibration, observation joints, USB identities, credentials, journals and
build artifacts are not published.
