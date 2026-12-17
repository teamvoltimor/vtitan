---
title: Make the speed-clamp tests exceed MAX_SPEED_MPS
priority: p1
section: vtitan
topics:
    - sweep
    - python
    - test-bug
---
Tests pass `0.5` expecting clamping to `MAX_SPEED_MPS` (`test_navigation_node.py:183,196`), but the profile `rev-hd-hex.../robot.toml:6` sets it to 0.58, so the clamp in `ros2_hardware_gateway.py:398` correctly returns 0.5. Pass a value above 0.58 or read the configured limit.

Acceptance: Both speed-clamp tests fail only when a value above the configured maximum is passed.

Filed from ralvaskills#v3hk8c triage, 2026-12-17.
