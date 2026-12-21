# Pixel grounding and motion preparation

This update keeps the four generic service/skill repositories unchanged. Device
execution and numerical IK remain in the Piper primitive. Package version 0.3.2
adds an optional **deployment utility**, not another robot controller or generic
service fork.

## Nearby IK and measured completion

Cartesian requests previously computed all 5 mm waypoints with general SLSQP IK
while the arm was stationary. The primitive now first tries bounded local least
squares with a precompiled URDF evaluator and analytic Jacobian. Local continuation
is limited to a 10 mm/5 degree neighborhood and a 0.15 rad maximum joint change;
a solution must independently pass the original kinpy FK at 0.5 mm/1 degree.
Nonconvergence returns to the original general solver. Startup checks accelerated
FK against the reference model; randomized FK/Jacobian regressions provide
additional offline coverage. Model bounds, speed limits and waypoint spacing
remain unchanged.

Completion checks inspect available feedback before waiting for the next sample.
They still require new post-command feedback, actual arrival and stationarity.
Logs record `ik_prepare_ms` and motion execution time separately. No anticipated
success, cross-stage commands or unconfirmed lifting is introduced.

The generic skill still serializes PREGRASP, APPROACH, CLOSE and RETREAT. Closing
requires three distinct stable feedback samples at a 0.12 second polling interval.
An unchanged skill cannot provide uninterrupted blending across this boundary.

## Jaw geometry

`geometry: fixed_pose`, a fixed approach quaternion and a hard-coded expected
width discarded the observed grasp direction/width. The tabletop profile now
uses the existing geometric planner for `flat_top` and `side_pair`, with two
180-degree symmetric candidates. The Piper URDF's joint7 prismatic axis,
transformed by its joint origin into link6, is -Y; `jaw_axis_offset_deg: 90`
expresses this closing axis. It must be rechecked if the physical gripper/model
changes. Arbitrary bounding boxes do not supply reliable grasp orientation and
may be rejected by the geometric planner.

## Optional pixel adapter for configured fixtures

A deployment investigation reproduced >100 px VLM center drift on effectively
unchanged images with identical measured arm joints. VLM identity recognition
alone did not guarantee valid absolute pixel coordinates. The optional adapter
forwards the original detection request to the configured VLM, then grounds the
explicitly configured colored fixture in the actual submitted image. It does
not estimate depth, alter the camera image, or change the homography.

The included example is for a controlled red/orange carrot fixture. It requires
one unambiguous color component, complete containment in the configured ROI,
measured shape/area limits and bounded agreement with the VLM semantic box.
It returns not-found for ambiguous, cropped, absent or inconsistent targets.
VLM not-found cannot become found. Holding-verification requests and unconfigured
objects retain their original upstream behavior; the adapter does not claim to
solve localization for arbitrary objects or scenes.

Configure this **before building**, after installing/calibrating the body:

```bash
cp config/manipulation/pixel_grounding.example.yaml config/manipulation/pixel_grounding.local.yaml
chmod 600 config/manipulation/pixel_grounding.local.yaml
```

In the private YAML, set `upstream_base_url` to the actual image-capable model
endpoint and teach the fixture HSV, ROI and area limits for the installation.
The example values are not a validated configuration for every workcell.
Credentials remain in the private robot manifest/environment and are forwarded
only to that configured upstream; they are not written in audit records.

Change **only** the private manifest's `object_detect_for_arm.config.vlm_base_url`
to `http://127.0.0.1:17862/v1`; keep its model and credential configured. Pilot
keeps its own upstream. `bash build.sh` builds the optional utility when the local
file exists. It can also be built separately:

```bash
bash tools/pixel_grounding/build.sh
```

`bash start.sh` uses `scripts/boot_with_grounding.py` to own the adapter child
process and the normal `rbnx boot`. The adapter binds loopback only. A startup
failure prevents robot boot; an adapter exit terminates that boot. The launcher
cleans up only its own child processes, not another port listener. Without a
local adapter file it runs normal robot boot. For a different config filename,
set `PIPER_GROUNDING_CONFIG` **inside the deployment container** and build the
utility explicitly; the default build detects only the documented local path.

The adapter keeps at most 100 local exposure/result pairs under its configured
`audit_dir`. These contain scene images and detections, not request credentials.
Camera `pick_audit_dir` is an additional optional primitive setting that saves
up to 100 exact capture exposures/metadata for diagnosing failed observations;
it is disabled when unset. Audit paths and all private files are excluded from
publication. Remove the local file and restore the detector's original upstream
URL to disable the utility.

## Validation and evidence limits

Offline checks compare 100 random FK configurations and 15 analytic Jacobians
against independent reference/finite differences, and test fallback, old feedback,
cancellation, faults, fixture absence/multiplicity, image-size mismatch and
credential-free auditing. They send no CAN or gripper commands.

On the existing installation, three fresh images after fixture grounding had
<0.5 px center variation, compared with >100 px before. One explicitly authorized
carrot grasp after repositioning to the calibrated area succeeded: visual evidence
showed the object between the jaws, measured holding=true, width=51.6 mm,
effort=0.469 Nm, stationary=true and no arm faults. The robot held the object;
it did not automatically place or return home.

Actual descent/lift IK preparation in that run was 647/575 ms; the earlier
runtime logged roughly 1.7–2.3 s. Offline nearby paths took about 0.16–0.18 s,
which is not the measured live latency. Close-to-retreat remained about 1.20 s.
This is one installation-specific trial, not a controlled speed benchmark,
long-term success rate, validation of the portable example, or a fresh Docker
image build. The old homography still had roughly 18.8 mm maximum fit residual;
no numerical offset or false new calibration result is supplied by this PR.
