---
title: Update navigator node tests to the RacingState API
priority: p1
section: vtitan
topics:
    - sweep
    - python
    - test-drift
---
track_navigator_node.py now uses `self._racing_state = RacingState()` (`src/ros2/race_state.py:51`); tests still set/assert `navigator._racing`, failing `TestControlLoop` (3) and `TestRobotStateGating` (2) in `test_navigation_node.py:586-677`. Update the tests to drive and assert `RacingState`.

Acceptance: 5 failing tests in ros2/test_navigation_node.py pass.

Filed from ralvaskills#v3hk8c triage, 2026-12-17.
