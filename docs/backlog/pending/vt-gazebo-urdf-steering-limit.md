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
