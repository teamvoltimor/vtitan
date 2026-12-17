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
