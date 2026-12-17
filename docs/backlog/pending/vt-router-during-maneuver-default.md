---
title: Reconcile tick_router_during_maneuver default with test and docstring
priority: p1
section: vtitan
topics:
    - sweep
    - python
    - test-drift
---
`test_core_navigator_router_during_maneuver.py:98` expects the default OFF and indexes call `[1]`, but `src/config/navigation/escape/escape.toml:36` sets `tick_router_during_maneuver = true` (ON since 2026-09-17) and the docstring at `navigator.py:1221` still says OFF. Decide the intended default and align config, docstring and test.

Acceptance: Config, docstring and test agree on the default.

Filed from ralvaskills#v3hk8c triage, 2026-12-17.
