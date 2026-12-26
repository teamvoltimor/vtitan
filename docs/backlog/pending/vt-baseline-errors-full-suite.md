---
title: Capture and group the 5 baseline errors that did not reproduce in the subset run
priority: p1
section: vtitan
topics:
    - sweep
    - python
---
The 38 baseline failures were triaged on 2026-12-17 and filed as 13 vtitan pending items (`vt-*`). The baseline run also reported 5 errors that did not reproduce in the focused run (38 failed, 198 passed, 0 errors; 258 s). Action: rerun the full suite `pixi run -e dev pytest -q -rf --tb=no` (about 321 s) and group the 5 errors, then file one item per cause or close this if they no longer occur. Do not raise timeouts or add retries.

Moved from ralvaskills#v3hk8c.

Progress (2026-12-26):
- Re-ran full suite (`cd src/python && pixi run -e dev pytest -q -rf --tb=short`, no timeout/retry changes): `19 failed, 1914 passed, 18 skipped, 12 xfailed, 4 xpassed, 6 warnings, 5 errors in 310.11s`.
- All 19 remaining failures map cleanly to the 5 remaining product-bug pending items: `vt-deviation-recovery-budget` (4), `vt-obstacles-blind-sign-discovery` (5), `vt-obstacles-challenge-collisions` (6), `vt-obstacles-sign-reengagement` (3), and `vt-router-during-maneuver-default` (1).
- Remaining: Re-run with `-rE --tb=no` (without `tail -n 120`, which clipped the `ERRORS` block from the captured log) to list the 5 error test IDs individually. Also spotted `PytestUnhandledThreadExceptionWarning` in `telemetry_bridge_node.py:602` (`InvalidHandle` on publisher teardown).
