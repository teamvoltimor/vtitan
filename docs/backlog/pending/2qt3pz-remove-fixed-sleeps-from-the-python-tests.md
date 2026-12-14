---
title: Remove fixed sleeps from the Python tests
priority: p1
section: vtitan
topics:
    - sleeps
    - python
---
28 test files under src/python/tests sleep (for example `test_race_tracker.py:131`, `time.sleep(0.01)`). Waits on timing are a flake source.

Action: Use the injected clock or an event the code already emits. Use pytest's polling helper with a named deadline where no signal exists.

Acceptance: No `time.sleep` in src/python/tests outside a named, bounded poll.
