# MDP branch update — 2026-11-13

This update synchronizes the reviewed desktop MDP-KERAN package to the GitHub `mdp` branch, based on `826815ce2a9b41e3b05a380a00b914432ada979c`. Changes are confined to `MDP-KERAN/`; team source packages outside that directory are unchanged.

Start with [PAIRED_MAP_REVIEW_20261113.md](PAIRED_MAP_REVIEW_20261113.md) and [README.md](README.md). Historical statements that an offline validation made no GitHub writes, and `github_mutations: false` in evidence, describe that earlier validation phase. This subsequent publication was explicitly requested by Keran.

The source, pinned map/capture data, regression evidence, reference snapshots and refreshed handoff ZIP are included. Reference snapshots are immutable copies of named team commits, not edits to team modules. The ZIP records the reviewed payload in its HANDOFF_MANIFEST.json; root SHA256SUMS covers the files published here.

Validation remains conditional: 115 source regressions passed, 20 installed spatial checks passed, and 24 installed source/config/launch files matched. No vehicle or Gazebo was launched for the paired-map review. World/map alignment lacks a second independent pair; B pre-placement and withdrawal endpoints remain blocked, and the current follower is forward-only. No navigation goal or autonomous mission is approved by this upload.

Only `mdp` is the publication target. This does not merge into `main` or approve a mission.

Verified remote mdp commit: [b437fbd00fb8e4a78751b60bc01aab61805e50ac](https://github.com/Wasam-Ma/Group17-Forklift/commit/b437fbd00fb8e4a78751b60bc01aab61805e50ac).
