---
title: Fix obstacle sign re-engagement on later laps
priority: p1
section: vtitan
topics:
    - sweep
    - python
    - product-bug
---
`test_obstacles_challenge_sim.py:210`: scenarios 0003/0006/0009 engage the sign only on lap 0 (`[(0,[0]),...]`). Signs must re-engage on later laps as specified.

Acceptance: The sign engagement pattern covers every lap for 0003/0006/0009.

Filed from ralvaskills#v3hk8c triage, 2026-12-17.

Progress (2026-12-26):
- Re-verified deterministically via `pixi run -e dev pytest tests/unit/test_deviation_recovery.py tests/unit/test_obstacles_challenge_sim.py --tb=short -q` (`18 failed, 88 passed in 319.79s`):
  - `go_obstacles_0003[East/counterclockwise]`: `[(0, [0]), (1, [0]), (2, [0]), (3, [0]), (4, [0]), (5, [])]`.
  - `go_obstacles_0006[South/counterclockwise]`: `[(0, [0]), (1, [0]), (2, [0]), (3, [0]), (4, [0])]`.
  - `go_obstacles_0009[North/clockwise]`: `[(0, [0]), (1, [0]), (2, [0]), (3, [0]), (4, [])]`.
- Left sign-routing/controller tuning untouched pending full 256-case corpus evaluation.
