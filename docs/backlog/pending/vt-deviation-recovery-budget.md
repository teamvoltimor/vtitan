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

Progress (2026-12-26):
- Confirmed all 4 cases still fail deterministically in the full suite (`19 failed, 1914 passed, 5 errors in 310.11s`): `test_wide_corridor[east-clockwise]` and `[west-counterclockwise]` for both lateral and heading kicks. Left controller tuning untouched to avoid regressing the wider simulation corpus without a focused controller redesign.
