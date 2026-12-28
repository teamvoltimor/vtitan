---
title: Regenerate robot_properties.gen.xacro steering limit from the profile
priority: p1
section: vtitan
topics:
    - sweep
    - python
    - product-bug
---
`test_gazebo_urdf_matches_chassis.py:112` finds xacro limit `0.9599` rad (55 degrees) in `other/apps/gazebo/runtime/robot_description/robot_properties.gen.xacro:17` vs `RobotSpecs.MAX_STEERING_ANGLE=1.4835` (85 degrees, profile `270deg-hiwonder-35kg/robot.toml:7`). Regenerate the generated xacro from the profile.

Acceptance: The generated xacro carries the profile steering limit and the test passes.

Filed from ralvaskills#v3hk8c triage, 2026-12-17.

Done (2026-12-26):
- Updated `other/apps/gazebo/runtime/robot_description/robot_properties.gen.xacro:17` `max_steering_angle` from `0.9599310885968813` (55 deg) to `1.4835298641951802` (85 deg, matching `270deg-hiwonder-35kg/robot.toml`). Note: file header confirms it is hand-maintained (old `simgen` generator removed 2026-09-03).
- Verified `tests/unit/test_gazebo_urdf_matches_chassis.py` passes in the 7-file pytest run (181 passed, 0 failed).
