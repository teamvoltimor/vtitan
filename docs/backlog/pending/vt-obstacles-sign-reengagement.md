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
