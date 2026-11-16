# Shared integration workflow

Created 16 November 2026. Integration owner: Ruijun Ma.

## Purpose

Use `integration/shared` for combining and testing the team's modules. This branch starts from main at `4350449092ef54176515e9fea897b080d69cf59f`. Module branches have NOT yet been merged into it. This is not an accepted autonomous system release.

## Collaboration

- Develop and submit module changes on each member's own branch through a pull request.
- Ruijun combines selected commits into this integration branch, resolves conflicts and records the tested environment and exact commands.
- Record interface changes (topics, types, services, states and parameters) and notify affected module owners before the combined test.
- Do not assume another developer's local checkout updates automatically. Fetch and explicitly select the intended branch/commit. Preserve local work before changing branches.
- Merge accepted integration changes into main only after review and relevant runtime checks.
- Keep individual contributor attribution in Git history. Do not share account passwords; collaborators should use their own GitHub accounts and repository access.

## Module snapshots at branch creation

| Module | Source branch | Observed commit |
| --- | --- | --- |
| Simulation baseline | main | 4350449092ef54176515e9fea897b080d69cf59f |
| Geometry | docs/geometry-handoff | 37b37da5e60ede9a8887dcbe3eaccab4522eff75 |
| Vision | feature/Imi-Detection | 44b3276afedcce7c708a5c325a46bdf9a83e3762 |
| Task manager | feature/task-manager | d4d26c81cf9d92afbd92dcfe2ae28838a105d17b |
| Navigation | mdp | e7a548e6dd87908caeb81ae8b1b3f51ce78c270f |
| Localisation | sushma-localisation-slam | 65ee073f1bfd8a3d68ce0fb89e95928761eb6a81 |

## Environment and acceptance

The original reference baseline is Ubuntu 26.04 ARM64 / ROS 2 Lyrical / Gazebo Jetty. Some module evidence uses Ubuntu 24.04 / ROS 2 Jazzy / Gazebo Harmonic. A team-wide acceptance platform decision is pending; creating this branch does not migrate the software.

Next integration checks: simulation and sensors; stable map/TF/localisation; navigation stop and control release; docking activation and controlled insertion; lift and genuine pickup verification; loaded navigation, placement and reverse withdrawal. Record actual behaviour, commit SHAs, exact run commands and remaining failures. Mocked feedback or manual commands do not demonstrate an autonomous full transfer.
