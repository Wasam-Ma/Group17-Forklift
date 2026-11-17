# B map and unloaded arrival publication — 18 November 2026

Code, map and evidence commit: [`84b1869`](https://github.com/Wasam-Ma/Group17-Forklift/commit/84b1869578ffbdf6cf93b3210705aba5dbb605a1), based on `mdp@be42648`. Only `MDP-KERAN/` changes. No teammate branch or main merge is included.

## Team entry points

- [B readiness and measured result](B_COVERAGE_READINESS_20261118.md)
- [New covered map directory](maps/large_room_covered_20261118/HANDOVER.md)
- [English draft for Imi](IMI_TRANSPORT_MESSAGE_20261118.md)
- Code: `MDP-KERAN/src/mdp_keran/`; copy this as the single navigation package in the integration workspace.
- Map: `MDP-KERAN/maps/large_room_covered_20261118/`; preserve its PGM/YAML and posegraph/data together with provenance.
- Actual accepted trial: `MDP-KERAN/evidence/b_coverage_20261118/run5/`.
- Reproduction: `MDP-KERAN/scripts/complete_b_coverage.py`; full commands and supported overlays are in the readiness report.

Build from the repository root on Jazzy:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --base-paths MDP-KERAN/src --packages-select mdp_keran
source install/setup.bash
```

The simulation harness additionally needs the pinned team `group17_forklift` and `group17_localisation` packages. It runs only on isolated ROS domain 208, creates a unique GZ partition and collects fresh pairs after restoring the map. These files are not a live transport plan for the team's active session.

## Accepted and remaining scope

One actual empty-fork MDP trial reached B's vehicle stop and released: 4.78 cm / 5.52° world error, within 5 cm / 0.10 rad; zero later velocity commands. Required B coverage is clear. Tests: **268 source**, **239 installed**, **42 installed files matched**; disabled loaded-launch and numerical request/arrival/release regression passed.

Loaded transport, pallet placement and parking execution remain unaccepted. Current payload measurement, live source-map revisions, a measured mission-time budget and pallet-level accuracy still need integration. The fixed old pickup preapproach is not reaccepted by this B test: including the original floor pallet makes its conservative map goal invalid. Select a fresh docking-compatible candidate. Read the readiness report before enabling a mission.

The original Sushma map and raw rejected trial records remain separate. Generated evidence is collapsed for review; code/tests/docs remain visible.
