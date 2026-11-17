# Loaded navigation to B — 18 November 2026

Latest actual coverage/empty-fork result: [B_COVERAGE_READINESS_20261118.md](B_COVERAGE_READINESS_20261118.md). The new map clears B and an actual unloaded MDP arrival passed. Loaded transport remains a separate acceptance task, including current payload, live map revisions and a measured mission-time budget.

This Keran navigation update is based on published `mdp@b08de5a`. It consumes the team's new `/task/transport_request`, calculates the vehicle-base placement goal, and stops/releases navigation on arrival. Only Keran's package and supporting files were changed. Teammate snapshots were downloaded read-only. The subsequent [world/map registration work](WORLD_MAP_REGISTRATION_20261118.md) ran an isolated empty-fork Gazebo/SLAM session and passed local registration. Loaded transport remains untested in physics; the adapter evidence below uses a numerical ROS plant.

## Reviewed sources and scene

- SLAM: `sushma-localisation-slam@1c03739956efe04b23027684a2cdfb2f4f830de0`, `maps/handover_2026-11-17/`. The PGM, YAML and handover document match their published SHA256 sums.
- Jazzy integration: `079af3b4ad44fea90a55fa36de27b8b0cd28a7b7`. The large-room model matches the handover's scene commit `958d089a78892469ddd271d4535f48496ecccbf7`.
- Pickup request producer: `src/group17_task_manager/group17_task_manager/pickup_handoff.py` and `pickup_handoff_core.py` in that integration snapshot.
- The operator reports successful automatic docking → insertion → stop → lift to 0.10 m in the 10×10 scene, reaching `TRANSPORT_REQUESTED` with ready/inserted/lifted true. This is a peer action-completion report; it is not a navigation-to-B or pallet-retention measurement.

The existing team B definition is retained: **pallet world pose `(3, 3, 0)`**. The pickup pallet is at world `(-1.45, -3, 0)`. The reserved parking pose is **world `(1, 3, π)`**, 2 m west of B, facing west. Parking is a preview only and is not connected to automatic execution.

## Vehicle goal and loaded envelope

The teammate's later unsynchronized stopped-load reference `(0.751442,-0.004045,-0.002721)` gives vehicle world goal `(2.248549775,3.002000314,0.002721)` and requires a **1.23 m loaded envelope**. It is retained as historical reference, not substituted for a current-session load measurement. See the registration report for its new-map conditional checks.

The requested pallet pose must not be sent directly as `/goal_pose`. The exact planar composition is:

`T_world_base_goal = T_world_pallet_B × inverse(T_base_carried_pallet)`

`T_map_base_goal = T_map_world × T_world_base_goal`

This includes the carried pallet's yaw and lateral offset. The runtime goal is the **placement base**, rather than the old pre-placement point 0.30 m short of it. For illustration only, the historical aligned offset `(0.673913, 0, 0)` gives world base `(2.326087, 3, 0)`. The tool has no historical offset default: a current measured carried pose is required. The full body/fork/pallet envelope is recalculated, with the existing engineering allowance and loaded-radius floor; Planner and Follower use the loaded profile.

The derived navigation map conservatively adds the confirmed scene's low box at world `(2,1)` and room walls. Original SLAM cells/files are unchanged. Parking assessment additionally inserts the placed pallet as an obstacle. Unknown cells remain blocked.

## Historical saved team-map result

The saved map is 205×206 cells at 0.05 m/cell, with **13.784% unknown cells**. The handover's two world/map observations were sequential, have no synchronized timestamps, and are separated by only **0.0911 m**. They do not satisfy the runtime registration checks: at least two synchronized, timestamped physical positions, a baseline ≥0.20 m, one identified session and a matching map digest. Passing those local checks would still not certify full-room localisation accuracy.

Using only the provisional transform for a conditional diagnostic:

- The unloaded route to world `(-3,-3,0)` passes the map check; Imi's final docking geometry remains separate.
- The reference loaded placement-base disk overlaps **596 unknown cells**; its route returns `invalid_goal`.
- The reserved parking pose and route are assessed in `map_review.json`; a blocked route is retained as blocked, not promoted to an accepted goal.

**Navigation on this saved map is not approved.** Extend coverage around B, the placement-base envelope and withdrawal/parking corridor, then provide current-session registration and the measured carried pose. The adapter will reject a missing/mismatched plan or blocked loaded route. Changes to source map content require a new checked plan; there is no unknown-to-free override.

## Runtime contract

| Interface | Meaning |
|---|---|
| `/task/transport_request` — String JSON | Consumes the published ready/inserted/lifted request, matching run_id, destination B and required loaded profile. Lift action completion alone does not confirm actual cargo |
| `/task/state` — String | Observes `TRANSPORT_REQUESTED` or `TRANSPORT`; does not overwrite the producer's task state |
| `/mdp/transport/confirmation` — String JSON | Requires matching run_id and plan_id, a fresh ROS stamp and `actual_load_confirmed=true` for this run |
| `/mdp/transport/map` — OccupancyGrid | Derived collision map supplied only when the checked source map matches |
| `/goal_pose` — PoseStamped | Exact map-frame vehicle-base placement pose and final heading |
| `/mdp/transport/lease` — String JSON | Fresh permission heartbeat; never acquires control by itself. The loaded Follower stops/releases if it expires or is revoked |
| `/task/transport_status` — String JSON | Run/plan identity, stage, rejection reason and `arrived_and_released` |
| `/task/transport_done` — Bool | True only after this leg's arrival and explicit release acknowledgement; use the JSON run_id to correlate transactions |
| `/mdp/transport/cancel` — Trigger | Revokes the lease and requests release; no automatic retry |

The adapter first confirms release, supplies the goal, verifies a matching path and loaded planning context, then explicitly requests navigation control. The Follower requires fresh stationary odometry. During motion the adapter monitors the request, task state, docking disable status, lift height, odometry, map and planning feedback. Cancellation, stale inputs, a changed run/map, or lowered lift revokes permission and requests release. This adapter never publishes velocity.

Arrival requires the current path/tracking event, final position within 0.05 m, final yaw within 0.10 rad, sustained stationary feedback and a release-service acknowledgement. Completion means **arrived and released**, not pallet placement. `placement_completed` and `parking_execution_enabled` remain false.

## Prepare and run after the missing inputs are available

Use the updated `src/mdp_keran/` package in an integration workspace. On the existing `mdp` branch its package location is `MDP-KERAN/src/mdp_keran/`; copy only Keran's package into the integration workspace, preserving teammate files and keeping one package instance. Build/source it in the selected ROS environment. This work was built and tested on Jazzy; no new Lyrical/Jetty acceptance is claimed.

Capture the current map without moving:

```bash
ros2 run mdp_keran capture_transport_map --output /tmp/current_map.json
```

Use `record_registration` from the [registration guide](WORLD_MAP_REGISTRATION_20261118.md) to produce matched `capture.json` and `registration.json` in the intended live session. A separate later map capture can change the digest and invalidate that registration binding. Do not invent timestamps, reuse the archived test-session transform on a new session, or relabel the provisional handover as verified. Measure the carried pallet after lift; alternatively derive its relative pose from simultaneous vehicle and pallet world poses. Replace all uppercase placeholders below with actual values:

```bash
ros2 run mdp_keran transport_plan \
  --map /tmp/current_map.json --registration /tmp/registration.json \
  --session-id CURRENT_SESSION --run-id CURRENT_RUN \
  --carried-in-base DX DY DYAW --start-map X Y YAW \
  --output /tmp/transport_inputs.json
```

Stop/release the previous navigation launch while preserving the same simulator, SLAM, vision and pickup_handoff process. Docking must already be disabled. Do not run a second task-state coordinator, v1 task manager, old Follower or Task Bridge alongside this transaction. Start the loaded stack, initially inactive:

```bash
ros2 launch mdp_keran loaded_transport.launch.py plan_file:=/tmp/transport_inputs.json
ros2 topic echo /task/transport_status std_msgs/msg/String --field data
```

The launch derives the required radius from the measured load. An explicit radius can enlarge it, never shrink it. Before enabling, inspect the reported run/plan IDs, actual cargo, route, final heading and scene. Then publish the one-run operator confirmation:

```bash
ros2 run mdp_keran confirm_transport \
  --run-id CURRENT_RUN --plan-id CURRENT_PLAN_ID --actual-load-confirmed
```

This flag is an explicit operator attestation, not an automatic vision check. It cannot bypass the current map, request, joint, docking, path or stationary-feedback checks. A successful confirmation starts only this approved leg.

## Scope after arrival and coordination with Imi

Per Keran's instruction, this update stops at B and releases navigation. Placement, lowering and complete reverse fork withdrawal are external actions. Parking is reserved for later and must be revalidated after those actions, including the placed pallet and the actual withdrawn base pose. The forward-only Follower is not used to fake a fixed-heading reverse withdrawal.

The current pickup_handoff producer has no transport-acceptance subscriber and keeps monitoring the raised lift. During transport it remains the request/state source. Before later lowering/parking, its lifecycle must be ended cleanly or extended by its owner to consume run-scoped transport feedback. Leaving it alive after lowering can trigger FAILED cleanup, repeated stops and navigation-release calls. The navigation adapter does not modify or override that teammate code.

Read [IMI_TRANSPORT_MESSAGE_20261118.md](IMI_TRANSPORT_MESSAGE_20261118.md) for a ready-to-send message. Verification evidence is in `evidence/large_room_transport_20261118/`. Synthetic ROS tests validate the interface sequence; they do not establish actual loaded transport, placement, withdrawal or parking acceptance.

## Verification of this local update

- Full source suite: **251 passed**. Installed navigation-package suite: **222 passed**.
- **39 installed runtime/configuration/launch/package files** match source hashes; installed imports resolve to the new package.
- The installed loaded launch starts disabled, requires the transport lease, and remains inactive with no plan. All three new data/confirmation CLI help commands pass.
- An isolated numerical ROS plant on Domain 202 exercised the real request topic, Planner, Follower and control services. Final error was **0.02414 m / 0.09434 rad**; the vehicle stopped, navigation released, and post-release velocity publication count was **0**. The harness used A* to exercise the interface pipeline; it did not validate MDP performance or loaded Gazebo physics.
- The saved-map review preserves original checksums and unknown cells. The parking reserve has clear reference-scene turn geometry, but its current provisional map endpoint/corridor is not approved.

See `evidence/large_room_transport_20261118/final_summary.json` for this initial interface stage, and `evidence/world_map_registration_20261118/final_summary.json` for the subsequent registration/source validation. Initial development failures remain in `work/new-map-20261118/`; no product acceptance threshold was relaxed. The new publication receipt records the mdp update after `b08de5a`.
