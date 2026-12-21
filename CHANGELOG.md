# Changelog

## v0.1 initialization (2026-12-16)

- Retain Yertle baseline and MIT license; keep original README as README.yertle.md.
- Add bilingual BAEKGU introduction, attribution, Ubuntu setup, verification gates and QUAD-SWARM roadmap.
- Add documentation-only research workspace. No hardware, firmware, ROS or simulation behavior changes. No new BAEKGU release tag created.

## 2026-12-17 — parallel roadmap revision (documentation only)

- Clarify inherited code versus new planned features, P0/P1/P2, dependencies, hardware/ROS/RL parallel tracks and Mac/Ubuntu roles.
- Define proposed quantitative acceptance gates, safety holds and evidence protocol. No new runtime or hardware PASS claimed.
- Preserve Yertle source/geometry and keep custom head retired. No new release tag or implementation change.

## 2026-12-21 — domestic servo evaluation (simulation evidence only)

- Record STS3215-C018 (12V 1:345) selection versus 7.4V variants and alternatives, with spec sources, in baekgu/tests/servo-c018/.
- Add PyBullet headless and Isaac Lab servo-limit scripts, a bench test script for STS bus servos, and a local-only patch script for C018 Isaac settings.
- Findings: inherited flat task lacks a base-height reward (policy crawled); Isaac Lab 2.3 ignores `velocity_limit` on implicit actuators. Inherited code unchanged. No gate PASS claimed.
- Add walking-load evaluation (eval_walk_load.py) results: inherited policy setup saturates knee torque even when standing, for both original and C018 limits; two penalty variants failed (collapse / no walking). Record purchase list and wiring rules. No gate PASS claimed.
