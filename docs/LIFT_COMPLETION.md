# Insertion and lift action completion

The default workflow is now **INSERTED -> LIFTING -> LIFTED**. No additional sensor is required. A complete ArUco marker is required during visual alignment and the 25 cm handover, but not during bounded insertion or the subsequent lift.

- `DONE` / `inserted: true` on `/docking/status` means the bounded insertion completed for the current docking run. It does not mean the lift completed.
- `lift_completion.py`, started by `vision.launch.py`, remembers that insertion result when docking is subsequently disabled to release velocity control. A new docking run or failure resets it.
- After insertion, issue the existing lift trajectory (for example `ros2 run group17_forklift lift.py 0.1`). The monitor observes that command and requires fresh, increasing `/joint_states` timestamps after the command, with the lift joint within 5 mm of the requested target for at least 0.2 simulated seconds.
- `/task/lifted` (`std_msgs/Bool`) becomes true and `/lift/status` (`std_msgs/String`, JSON) becomes `LIFTED`. Lowering, a new run, or stale joint/clock feedback clears the result.
- The default vision launch no longer starts `pickup_verifier.py` and does not publish `/task/pickup_ok`. The old visual verifier remains available as legacy source only.
- The v1 task manager ends at `LIFTED` after insertion and fresh post-command joint feedback, without a `VERIFY_PICKUP` marker gate. This does not add navigation/docking activation or transport/placement to that older state machine.

`LIFTED` confirms insertion and the lift action. It does **not** independently verify that a pallet was present, remained on the forks, or reached Point B. The status explicitly includes `pallet_retention_verified: false`. This distinction changes the completion criterion, not the existing vision/odometry insertion method.

## Inspect the result

Use the same ROS environment and domain as the simulation:

```bash
ros2 topic echo /lift/status std_msgs/msg/String --field data --full-length
```

Keep the vision launch running while issuing the lift command. The monitor cannot reconstruct an insertion/lift that happened before it started; do not repeat the previous successful physical test solely to manufacture this new status.

## Validation

Offline regressions cover insertion alone, missing insertion, post-command joint feedback, stale/duplicate/future data, lowering/new-run resets, and the revised task-manager completion gate. The live R3 insertion and manual 0.10 m lift were reported successful by the operator before this change; the new `LIFTED` publication has not yet been exercised in Ubuntu/Gazebo. Jazzy/Harmonic runtime remains untested here.
