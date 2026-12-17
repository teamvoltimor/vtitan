---
title: Investigate the LidarLocalizer accuracy regression
priority: p1
section: vtitan
topics:
    - sweep
    - python
    - product-bug
---
Two failures point at `src/navigation/localization.py:142`: `test_navigation_node.py:270` gets pose.y `1.37625` vs expected `1.5`, and `test_navigation_node_blind.py:86` gives right-layout error `0.1219` > wrong-layout `0.1141`. Confirm whether this is a shared localizer regression and fix the code.

Acceptance: Both localization tests pass with a diagnosed cause.

Filed from ralvaskills#v3hk8c triage, 2026-12-17.
