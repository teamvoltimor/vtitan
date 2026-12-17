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
