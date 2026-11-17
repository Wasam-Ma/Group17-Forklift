# Imi — visual docking, insertion and placement behaviour
## Required files
- [Detector](../../src/group17_forklift/tools/aruco_node.py)
- [Docking controller](../../src/group17_forklift/tools/alignment_test.py)
- [Docking logic](../../src/group17_forklift/tools/vision_core.py)
- [Vision launch](../../src/group17_forklift/launch/vision.launch.py)
- [R3 contract](../../docs/DOCKING_R3.md), [lift completion](../../docs/LIFT_COMPLETION.md)
- [Geometry](../../docs/geometry/README.md) and [B references](../../docs/geometry/DROPOFF_B.md).

## Inputs
Camera 2 image/calibration, image-time TF, marker ID17/0.10 m, fusion READY and fresh fused odometry. These interfaces exist. Keran must stop/release navigation before docking activation. A complete map is not required for isolated docking development.

## Today
Use the repaired integration implementation as the baseline; do not overwrite it with the older teammate version. Jointly accept the proposed navigation start pose with Keran. Check alignment, approximately 25 cm visual handover, bounded insertion and current-run completion. Define placement/lowering/withdrawal feedback with Ruijun.

## Wednesday
Complete placement/withdrawal behaviour and cancellation/stale-input tests. Marker loss before valid visual handover stops motion; expected loss after handover does not replace the fresh-odometry insertion checks. Do not require complete-marker visibility for LIFTED. B's green zone is not an existing ArUco marker; agree the actual placement reference before implementing that step.
