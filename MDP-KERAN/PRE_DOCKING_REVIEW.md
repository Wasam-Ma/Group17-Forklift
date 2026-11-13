> Later local update: the new selector chooses the 35 cm gap candidate conditionally; see [NAVIGATION_CONTRACT_20261114.md](NAVIGATION_CONTRACT_20261114.md). Historical candidates below remain diagnostic.

# Pre-docking review — paired map, 2026-11-13

See [PAIRED_MAP_REVIEW_20261113.md](PAIRED_MAP_REVIEW_20261113.md), with numerical results at `evidence/paired_map_20261113/reverified/review.json`.

The new 126 x 126 paired map replaces the older saved maps only for this conditional offline review. Current-base to the world (0.15,0,0) and (0.10,0,0) candidates yields MDP/A* paths on its SLAM grid. The world/map transform is a single provisional pair and no goal is selected.

The 20 cm fork-gap candidate overlaps the production circle envelope around the reference pallet by about 3.61 cm. A 25 cm gap candidate has only about 1.39 cm in that particular check and remains diagnostic. Actual marker capture, current fixture geometry and docking readiness remain unverified. The historical x=0.55 candidate has already crossed the pallet entry plane; x=0.25 has insufficient sweep allowance.

Transport destination Point B is distinct from the old pre-docking candidate label B. Its pre-placement and withdrawn vehicle goals are blocked under current pooling/inflation. Full-turn clearance at the withdrawn pose fails even though its fixed-heading hull sweep passes. No candidate is a motion command or runtime approval.
