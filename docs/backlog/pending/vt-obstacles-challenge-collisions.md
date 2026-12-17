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
