# Task manager: insertion and lift action completion

Default sequence:

`NAVIGATE -> DOCK -> CONFIRM_INSERTION -> LIFT -> LIFTED`

Timeouts still stop the vehicle and report `/task/failure`. Inputs are live by default (`mock_inputs:=false`). Navigation/docking activation and transport/placement remain integration work; this v1 node only consumes the documented completion inputs.

| Interface | Meaning |
| --- | --- |
| `/task/navigation_done` | Navigation input |
| `/task/docking_done` | Alignment input |
| `/task/insertion_ok` | Bounded insertion input |
| `/lift_controller/joint_trajectory` | Real lift command, default target 0.10 m |
| `/joint_states` | Fresh post-command lift feedback; within tolerance for 0.2 simulated seconds |
| `/task/state` | State changes; final action state is `LIFTED` |
| `/task/failure` | Timeout reason |

`/task/pickup_ok` is no longer an input. `LIFTED` confirms the commanded lift reached its target after insertion; it does not independently prove pallet retention or whole-mission success. No additional sensor is required. The separate `lift_completion.py` monitor in the vision launch publishes `/task/lifted` and `/lift/status`, including for manual `lift.py` commands.

For a synthetic navigation/docking/insertion sequence with real lift feedback, use `ros2 launch group17_task_manager task_manager.launch.py mock_inputs:=true`. For the timeout demo add `mock_fail_stage:=DOCK timeout_dock:=10.0`. These mock inputs do not certify autonomous pickup.

Parameters: `use_sim_time`, `mock_inputs`, `mock_delay`, `mock_fail_stage`, `lift_joint`, `lift_height`, `lift_move_time`, `lift_tolerance`, and `timeout_navigate/dock/confirm_insertion/lift`.
