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

Done (2026-12-26):
- Re-ran full suite with `-rE --tb=short` (saved to scratch log): `19 failed, 1914 passed, 18 skipped, 12 xfailed, 4 xpassed, 4 warnings, 5 errors in 338.49s`.
- All 5 errors shared one root cause in `tests/hardware/pi5/test_imu_bno08x_mcp2221_uart_rvc.py:30`: the `driver` fixture called `RVCConfig()` without the required env-only `port` field (`BNO08X_UART_RVC_PORT`), raising `ValidationError` at setup across `test_connect`, `test_find_mcp2221`, `test_start_polling`, `test_get_data`, and `test_quaternion_conversion`.
- Fixed fixture to pass `port=os.environ.get("BNO08X_UART_RVC_PORT", "")` (matching the `Config.port` auto-detect contract; tests already `pytest.skip` when no hardware is attached).
- Verified `cd src/python && pixi run -e dev pytest tests/hardware/pi5/test_imu_bno08x_mcp2221_uart_rvc.py -q -rs` -> `1 passed, 4 skipped, 0 errors in 1.19s`.
- Note: also observed two pre-existing `PytestUnhandledThreadExceptionWarning` teardown warnings in `telemetry_bridge_node.py:602` (`InvalidHandle` after publisher destruction).
- Follow-up (2026-12-26): Fixed the `InvalidHandle` teardown race in `telemetry_bridge_node.py` (`_shutting_down` guard in `destroy_node()`, commit `1fd3a12e`, pushed to `origin/master`). Verified `tests/ros2/test_telemetry_bridge_node.py` -> `18 passed in 1.41s`, no `InvalidHandle` traceback.
