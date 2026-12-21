# Source provenance

- Body repository baseline: `c2a9b4ad3d60b8be0f284e79647a1d05c0a31519`.
- Generic detection, grasp planning, manipulation and pick: remote URLs in `robonix_manifest.yaml`; tested revisions in `catalog/upstream-lock.json`.
- Runtime and SDK: `vendor/PINS.md`.
- Primitive adaptations and retained packages: `docs/UPSTREAMS.md`.
- Publication inventory: `catalog/publication.json`.

Third-party ROS drivers, models and SDK assets retain their existing licenses.
Local credentials, calibration results, hardware serials and runtime journals are excluded.

The bounded local IK evaluator, fixture grounding utility and acquisition audit
are body-local adaptations documented in `docs/PICK_GROUNDING_AND_MOTION.md`.
They do not modify the generic service/skill repositories.
