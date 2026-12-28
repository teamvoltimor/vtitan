---
title: Fix obstacles 0003/0006/0009 collision, wrong-side and lap regressions
priority: p1
section: vtitan
topics:
    - sweep
    - python
    - product-bug
---
`test_obstacles_challenge_sim.py:86-87,243`: 0003 collides at `(0.846,1.024)`; 0009 collides in vision `(0.831,0.912)` and demo laps 0; 0006 demo laps 0 and pass-side sign `[4]`, vision fails. Six failures across three symptoms. Diagnose and fix the simulation/controller behavior.

Acceptance: The six collision, wrong-side and zero-lap cases pass.

Filed from ralvaskills#v3hk8c triage, 2026-12-17.

Progress (2026-12-26):
- Re-verified deterministically via `pixi run -e dev pytest tests/unit/test_deviation_recovery.py tests/unit/test_obstacles_challenge_sim.py --tb=short -q` (`18 failed, 88 passed in 319.79s`):
  - `go_obstacles_0003[East/counterclockwise]`: demo and vision collide at `(0.8465, 1.0239)` (`laps_completed=0`).
  - `go_obstacles_0006[South/counterclockwise]`: demo completes `0` laps (`collided=False`); vision fails at `(0.6830, 1.8373, -1.4281)`.
  - `go_obstacles_0009[North/clockwise]`: demo completes `0` laps; vision collides at `(0.8313, 0.9118, 2.0450)`.
- Left controller tuning untouched pending full 256-case corpus evaluation.
