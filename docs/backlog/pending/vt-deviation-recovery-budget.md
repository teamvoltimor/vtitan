---
title: Restore deviation recovery within 150 steps on wide east/west corridors
priority: p1
section: vtitan
topics:
    - sweep
    - python
    - product-bug
---
Wide corridor east-clockwise and west-counterclockwise, lateral and heading (`test_deviation_recovery.py:96,107,129`) recover in 356-373 steps against a budget of 150; success=True, collided=False, laps 3/3. Deterministic, not a wait flake.

Acceptance: All four deviation-recovery cases recover within the 150-step budget.

Filed from ralvaskills#v3hk8c triage, 2026-12-17.
