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

Progress (2026-12-26):
- Done: Removed fixed sleeps in `tests/unit/test_race_tracker.py:131` (monkeypatched `time.perf_counter`, dropped unused `import time`) and `tests/ros2/test_command_channel.py:73` (replaced polling sleep loop with `first_thread.join(timeout=10.0)`). Confirmed `tests/ros2/test_telemetry_ingest_channel.py:372` is already a named bounded `_wait_until` helper.
- Remaining: 11 `time.sleep` calls remain under `tests/hardware/` (`pi5/test_imu_bno08x_*.py` [5], `pi_zero/test_motors.py` [6]) for physical motor spin / IMU settle waits (requires hardware-in-the-loop refactor or explicit exemption decision).
