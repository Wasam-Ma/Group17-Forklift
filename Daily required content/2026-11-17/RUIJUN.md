# Ruijun — integration, mission orchestration and shared fixture
## Required files
- [Integration launch](../../src/group17_forklift/launch/integration.launch.py)
- [Task manager](../../src/group17_task_manager/group17_task_manager/task_manager.py)
- [Lift action monitor](../../src/group17_forklift/tools/lift_completion.py)
- [Geometry confirmation](../../docs/geometry/target_confirmation.json)
- [B reference](../../docs/geometry/DROPOFF_B.md)
- [R3 runner](../../run_repaired_docking.py)

## First handover today
Specify the common integration commit/fixture, make geometry available, and confirm provisional B pallet target/heading with the team. Ask Keran and Imi to jointly accept the pre-docking base pose. Existing geometry references are available; no new CAD model is needed.

## Today
Integrate current submissions, test LIFTED publication, and extend orchestration for navigation arrival -> stationary release -> docking -> insertion -> commanded lift. Current v1 task manager does not automatically activate docking or complete transport/placement. Preserve a single velocity owner and current-operation feedback.

## Wednesday
Connect loaded transport, lowering and withdrawal. Record repeated autonomous A-to-B runs and principal failure cases; save commit/config/commands. Keep live Lyrical evidence separate from Jazzy compatibility checks. Retain actual visual handling inspection; do not claim independent pallet-retention sensing.
