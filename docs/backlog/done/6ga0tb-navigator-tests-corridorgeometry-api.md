---
title: Update navigator tests for the CorridorGeometry `_plan` and widths API
priority: p1
section: vtitan
topics:
    - sweep
    - python
    - test-drift
---
`_plan` takes `CorridorGeometry` (`track_navigator_node.py:1464,1480`), but tests call the removed `navigator._to_widths_dict()` (`test_navigation_node.py:575`) and `navigator._plan(dict)` (`test_navigation_node_blind.py:208`), raising AttributeError. Build and pass CorridorGeometry in the tests.

Acceptance: Both AttributeErrors are gone.

Filed from ralvaskills#v3hk8c triage, 2026-12-17.

Done (2026-12-26):
- Updated `tests/ros2/test_navigation_node.py:575` to call `navigator._believed_geometry().to_widths_dict()` and `tests/ros2/test_navigation_node_blind.py:208` to pass `CorridorGeometry.from_width_dict(...)` to `navigator._plan(...)`.
- Verified both tests pass in the 7-file pytest run (181 passed, 0 failed).
