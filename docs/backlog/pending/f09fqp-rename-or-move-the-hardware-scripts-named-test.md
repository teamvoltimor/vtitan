---
title: Rename or move the hardware scripts named test_*
priority: p2
section: vtitan
topics:
    - layout
    - python
---
`src/python/scripts/hardware/test_motors.py` and similar are hardware scripts, not tests. pytest uses `testpaths = tests`, so they are not collected, but the name tells people they are tests.

Action: Rename them to a non-test name (for example `motors_check.py`) and update any references.

Acceptance: No file under scripts/ matches `test_*.py`.
