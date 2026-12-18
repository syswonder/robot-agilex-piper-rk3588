# Package upstreams

The four generic manipulation packages are remote `url` + `branch` dependencies,
following the Nova2 body manifest. Their source is not vendored or modified here.
`catalog/upstream-lock.json` records each upstream URL, the selected `main` branch
and the commit used for validation. This is provenance, not a runtime SHA lock:
Robonix clones the branch into `rbnx-boot/cache/` and may reuse existing checkouts.
Use the normal `rbnx update` workflow and revalidate before adopting later changes.
The `v0.2.0` tags in Nova2 predate fixes already used by this deployment, so we
retain `main` rather than downgrading. Original package identities and licenses
remain upstream; only this body and its own primitives are changed by this PR.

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
