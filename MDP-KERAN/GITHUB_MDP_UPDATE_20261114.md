# MDP branch update — 2026-11-14

This publication updates only `MDP-KERAN/` on the `mdp` branch, based on published commit `b437fbd00fb8e4a78751b60bc01aab61805e50ac`. It includes the subsequent local navigation contract and known-space exploration provider. Team source packages and `main` are outside this publication.

- Approach selection checks current map-frame pallet targets, reachability, continuous body clearance and final heading. The follower confirms fresh stationary odometry before releasing control, and never reacquires control from a path refresh.
- The exploration provider selects known-space observation goals, supports a focused Point B region, and tracks ID-matched start/arrival/failure receipts and actual post-arrival map changes. Unknown cells remain blocked. The provider publishes previews and protocol state only; task-manager execution integration is still pending.
- Full source regressions: 178 passed. Installed exploration regressions: 42 passed. All 29 installed source/config/launch files matched. Eight pinned-map diagnostics passed conditionally, including a B observation candidate predicting visibility of two unknown cells.
- No vehicle/Gazebo run, physical stop validation, sensor calibration, new SLAM coverage or mission acceptance is claimed. World/map alignment remains provisional. B placement/withdrawal and a dedicated reverse controller still require validation/integration.

Read `EXPLORATION_POLICY_20261114.md`, `NAVIGATION_CONTRACT_20261114.md`, and `evidence/exploration_20261114/final_summary.json`. Statements in the frozen review documents and evidence that GitHub was not updated describe those earlier local verification phases; this later upload was explicitly requested by Keran.

`MDP-KERAN-handoff.zip` is the frozen reviewed desktop snapshot. Its internal manifest identifies 846 payload files; the root publication manifest records that payload and archive digest. Root `SHA256SUMS` additionally covers publication metadata and the archive. This upload does not merge into main or approve autonomous motion.
