# Whole-robot Hub submission

Keep the existing name `robonix.robot.agilex.piper_rk3588`, source repository
https://github.com/syswonder/robot-agilex-piper-rk3588 and root
`robonix_manifest.yaml`. This update is version 0.3.2 of the existing body.

Generic manipulation packages use the Nova2-style `url` + `branch` remote
dependencies, with original names and licenses. No copied generic source or Piper
forks are published. `catalog/publication.json` and `catalog/package-paths.json`
list only bundled packages; the four remote URLs must resolve to entries in the
pinned official catalog snapshot (`catalog/dependency-index.yaml`, commit
`d40b7a7164a93324156bbaa7cbd864bf0cf45ad2`). `catalog/upstream-lock.json` records tested commits for
provenance; `main` is not a fixed commit pin. CI uses the runtime revision in
`vendor/PINS.md`.

## Checks

Install `catalog/requirements.txt` in Python 3.11+, then run:

```bash
python scripts/check_standard_deployment.py
python scripts/catalog_common.py
python scripts/export_package_submission.py
git clone https://github.com/syswonder/robonix-package-catalog .catalog-checker
git -C .catalog-checker checkout 65cf91c32acb52e0ec72ff7ef4a003c02c78f00f
python scripts/check_package_submission.py --catalog-source .catalog-checker
```

The validator uses the official checker with this repository's source inventory.
Local checks do not assert that default-branch or Hub synchronization passed.
Artifacts and hashes go under ignored `dist/`. Export scans for credentials and
excludes private configuration.

Build with `bash build.sh` using the documented container/runtime. This installs
dependencies and generates wire types from the committed primitive IDL. In a
built container, offline primitive tests are:

```bash
PYTHONPATH=primitives/primitive-agilex-piper-arm-rbnx/rbnx-build/codegen/proto_gen \
  primitives/primitive-agilex-piper-arm-rbnx/rbnx-build/venv/bin/python \
  -m unittest discover -s tests -p 'test_primitive_smooth_motion.py'
PYTHONPATH=primitives/primitive-agilex-piper-arm-rbnx/rbnx-build/codegen/proto_gen \
  primitives/primitive-agilex-piper-arm-rbnx/rbnx-build/venv/bin/python \
  -m unittest discover -s tests -p 'test_standard_primitive.py'
```

Camera tests also need `/opt/ros/humble/setup.bash` and the camera's virtualenv.
After `rbnx build` fetches the dependencies, run each generic package's tests from
`rbnx-boot/cache/<repository-name>/` with
`PYTHONPATH=.:rbnx-build/codegen/proto_gen:rbnx-build/codegen/robonix_mcp_types`
and `rbnx-build/venv/bin/python -m unittest discover -s tests`.
These tests use simulated SDKs/feedback, never issue CAN commands, and cannot
replace installation-specific calibration and physical grasp validation.

## Hub update

Review and merge the source PR, wait for package checks, then verify the Hub's
synchronized version, source and dependencies. Expect `object_detect_for_arm`,
`grasp_planning`, `arm_manipulation` and generic `pick`; the legacy services and
vertical-grasp skill must disappear. A pending PR is not a published Hub update.
