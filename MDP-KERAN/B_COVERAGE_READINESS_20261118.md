# B coverage and actual unloaded arrival — 18 November 2026

**The empty forklift has now autonomously reached the vehicle stop associated with Point B, stopped and released navigation control in the team's actual 10×10 Gazebo scene.** Observed coverage supports B, the conditional loaded route and the parking reserve. This is one successful unloaded trial; loaded transport, pallet placement and parking execution remain unaccepted.

## Actual result

| Check | Measured result |
|---|---|
| ROS / simulator | Jazzy / Harmonic; slam_toolbox 2.8.5 |
| Scene | Pinned integration `079af3b`, matching large-room model `958d089` |
| Map/registration session | `84db976b575a4b3780fbcbe5c9fdc978` |
| Autonomous start, world | `(-3.0000, -0.0238, 1.5708)` |
| Vehicle goal, world | `(2.248549775, 3.002000314, 0.002721)` |
| Actual stopped base, world | `(2.201651151, 3.011268977, 0.099133301)` |
| World position error | **4.78 cm**, limit 5 cm |
| World heading error | **5.52°**, limit 0.10 rad / 5.73° |
| Map position / yaw error | 2.96 cm / 0.08414 rad |
| Stop / handover | Stopped feedback, `docking_ready`, explicit release-service acknowledgement |
| Commands after release | **0** over the measured 1.5 s observation |
| Navigation wall time | 200.8 s on this VM |
| Planner / actual load | MDP plus checked geometric path simplification / **unloaded** |
| Planning radius | 1.23 m; actual empty profile retained, not relabelled as loaded physics |
| Final same-session pose pairs | 4, spanning 7.949 m; max sample residual 3.36 cm |

The world-space result is checked independently against Gazebo model ground truth; motion during the autonomous leg uses the actual Planner/Follower, SLAM, TF and odometry. The diagnostic command publisher is destroyed before the Follower starts. Planner and Follower run as separate ROS processes. No docking, lift, cargo attachment, teleport, placement or reverse-withdrawal action ran. The initial movement to the autonomous start was assisted surveying, not an accepted autonomous leg.

The result is near the current position/heading limits. It establishes this tested empty-fork arrival, not repeatability, global localisation accuracy, a loaded mission success rate or hardware readiness.

![Actual unloaded MDP trajectory](evidence/b_coverage_20261118/actual_B_arrival.png)

## Coverage is now sufficient for these previews

The earlier registered map had 530 unknown cells within the reference B envelope. After real simulated laser observations from multiple viewpoints, the delivered map has **zero B-envelope blockers**. Unknown cells remain unchanged until observed; none were manually filled as free. The final map still has 2.079% unknown cells overall, including areas outside these required routes.

- Reference loaded pickup-to-B route: `success`, continuous source-map sweep clear at 1.23 m.
- B endpoint/full orientation disk: clear in the derived map and actual scene check.
- The old fixed pickup preapproach world `(-3,-3,0)` is rejected by the conservative map planner once the actual floor pallet is added as an obstacle. Select a new docking-compatible candidate rather than treating the map-only result without that pallet as acceptance. This does not invalidate the tested B leg, which started at world `(-3,0)` after assisted surveying.
- Parking reserve world `(1,3,π)`: endpoint and conditional post-withdrawal route clear offline. **No parking motion executed.**

The loaded preview assumes pickup has removed the original pallet from the floor. During the actual empty-fork arrival test, that pallet remained present and was conservatively included as an obstacle. The loaded preview still uses the teammate's unsynchronized historical carried offset; it is not a current payload observation.

## Delivered map and code

Map directory: **`MDP-KERAN/maps/large_room_covered_20261118/`** on `mdp`:

- `forklift_covered.pgm` and `.yaml`: exact trinary export; re-import matches the captured grid digest.
- `forklift_covered.posegraph` and `.data`: actual serialized SLAM state. This graph was successfully reloaded in a new Gazebo session before the accepted trial.
- `capture.json`, `registration.json`, `registration_bundle.json`: matched archived map and four synchronized stationary observations from the accepted session.
- `SHA256SUMS.txt`, `HANDOVER_METADATA.json`, `HANDOVER.md`: provenance, checksums and limits.

Source map digest: `30a5a1455e1f12fc106fc7529f2e4133cd61fc5535491d8733772f72bdce9e6e`.

Sushma's original map and teammate branches remain unchanged. The new directory is a separately identified Keran map artifact. Loading a new scene requires new live registration/localisation checks; do not reuse archived ROS timestamps or treat an archived transform as a live motion permit. Lyrical/Jetty has not been validated with this binary posegraph.

Navigation fixes are in `planner_node.py` and new `path_smoothing.py`. Replanning previously sent a snapped current-cell centre back to the forward-only Follower and repeatedly invalidated free shortcut cells. The revised output uses conservative shortcuts through **already inflated, permitted planning cells**, preserves the exact goal/heading, and retains a direct-to-goal segment only while it remains collision-checked. Other off-policy states still require replanning. Closed-cell corner/edge contact rejects a shortcut; unknown cells stay blocked in production. Inflation and arrival/release tolerances were not reduced.

The large-room loaded launch now selects `goal_capture_ratio=0.2`, matching the tested 1 cm inner capture radius inside the unchanged 5 cm outer acceptance limit. It also exposes `mission_timeout` as an argument, retaining the 180 s default. The empty trial took 200.8 s; select a measured wall-clock budget before a loaded VM trial. For example, `mission_timeout:=300.0` is a candidate budget to assess, not a loaded acceptance result. Sensor/lease timeouts remain unchanged.

## Reproduce the accepted workflow

Use the pinned team simulator/localisation packages and updated Keran package on Jazzy/Harmonic. Build/source the packages; ensure the new large-room team overlay takes precedence over older scene installations. Use a new writable output directory. The isolated harness starts its own scene/SLAM, uses a unique GZ partition, and closes its children:

```bash
export ROS_DOMAIN_ID=208
python3 scripts/complete_b_coverage.py --navigate-b \
  --resume-map maps/large_room_covered_20261118/forklift_covered \
  --resume-evidence evidence/b_coverage_20261118/run2/result.json \
  --output /tmp/new_B_validation
```

The prior survey evidence supplies only a localisation initialization hint. The new session collects and validates its own stationary pairs; it never relabels the old session. Empty surveying uses checked short turns/translations and Gazebo assistance. The autonomous leg uses the actual MDP Planner/Follower with blocked unknown cells and the source/scene clearance checks. Keep this separate from the team's active domain and do not start an additional control owner inside this test domain.

To generate another survey without using the saved graph, omit both resume arguments and omit `--navigate-b` if only mapping is intended. This is simulator-assisted mapping, not accepted autonomous exploration.

## Loaded integration with Imi remains a separate test

The interface consumer in [TRANSPORT_B_HANDOFF_20261118.md](TRANSPORT_B_HANDOFF_20261118.md) remains implemented. Before enabling it:

1. Select the intended live map/version and recheck its world/map alignment. Keep the current simulation/localisation session alive.
2. Record simultaneous, stamped vehicle/pallet poses after lift for that run, derive `T_base_pallet`, and explicitly confirm actual cargo. The supplied offset `(0.751442,-0.004045,-0.002721)` remains historical reference.
3. Recompute the map-bound loaded plan, final heading and required radius. Check live map revision handling: the adapter deliberately rejects changed source digests. This empty navigation trial replanned through live map updates; it did **not** validate a loaded adapter transaction through those updates. Stable-map integration or bounded online revalidation is still required.
4. Agree the pallet-level placement tolerance and the external placement/lowering/withdrawal ownership. With the historical offset only, composing this empty trial's final base pose predicts pallet centre `(2.949804,3.081615)` — about **9.58 cm** from B. This is a hypothetical calculation, not an actual load measurement. Passing the base tolerance alone does not certify pallet placement precision.

Arrival means stopped/released. The request producer's raised-lift monitoring must be ended or extended by its owner before later lowering. Parking execution remains disabled until external placement/lowering and complete fork withdrawal are confirmed.

Evidence is in `evidence/b_coverage_20261118/`. Earlier rejected attempts remain separate; no failure was turned into a pass by changing the 5 cm / 0.10 rad acceptance limits. The accepted run is `run5/`. Current code and complete final validation are identified by the new publication receipt.


## Final code verification

The final source suite passed **268 tests**; the final installed-package suite passed **239 tests**. All **42 installed runtime/configuration/launch/package files** match source. The installed loaded launch remains inactive without a plan, enforces the loaded lease, selects the tested 0.2 capture ratio, and exposes a positive mission budget. The numerical ROS transport transaction also passed with the updated Planner: about 0.99 cm / 0.06281 rad, stopped/released and zero later commands. This numerical transaction is not loaded Gazebo evidence.

An earlier installed test run under concurrent simulation load rejected a stale positive-test pose as designed. The final complete suites passed after the physics run closed; the busy-run log is retained. The test node/vehicle domain was checked empty after teardown.
