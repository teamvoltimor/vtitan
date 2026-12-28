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

Progress (2026-12-27):
- Root-caused with per-step cross-track traces (scratch diagnostics, not committed). Clockwise converges once (err 0.0125 m at step 61, SOUTH corridor) then diverges to ~0.34 m through the bottom corner with no replan in that window (next replan at step 214): a real corner-tracking divergence on a static path, not a width-belief replan artifact. Counterclockwise passes only because its robot stays on-path pre-kick (err <0.1 m at step 148), so the 0.08 m kick recovers in 27 steps; the failing combos kick a robot already 0.25-0.34 m off-line, and the four width-confirm replans (0.25-0.40 m each at steps 36/214/352/485) reset the 150-step clock. Measurement matches `find_recovery_envelope` and adr:0087, so the budget is correctly detecting a real defect. Fix requires the deferred focused controller redesign (corner tracking) plus a 256-case corpus eval; owner-gated, controller untouched.
