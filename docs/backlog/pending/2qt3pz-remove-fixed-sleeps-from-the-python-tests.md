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

Progress (2026-12-26, cont.):
- Done: Replaced the 3 bare `time.sleep(0.2)` polling waits in `tests/hardware/pi5/test_imu_bno08x_mcp2221_uart_rvc.py` (`test_start_polling`, `test_get_data`, `test_quaternion_conversion`) with a named bounded `_wait_for_data(driver, timeout_s=0.25, interval_s=0.02)` helper. Verified with `pixi run -e dev pytest tests/hardware/pi5/test_imu_bno08x_mcp2221_uart_rvc.py tests/ros2/test_telemetry_bridge_node.py -W error::pytest.PytestUnhandledThreadExceptionWarning -q` (`19 passed, 4 skipped, 6 warnings in 2.92s`, 0 errors, 0 thread exceptions).
- Remaining: 5 interactive CLI loop sleeps (non-pytest: `pi5/test_imu_bno08x_mcp2221_i2c.py:167`, `pi5/test_imu_bno08x_mcp2221_uart_rvc.py:142`, `pi_zero/test_motors.py:{199,204,212}`) and 3 physical motor dwell holds (`pi_zero/test_motors.py:{117,127,141}`) awaiting owner exemption decision.
