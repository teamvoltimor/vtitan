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

Done (2026-12-26): Confirmed `src/config/navigation/escape/escape.toml:36`
intentionally ships `tick_router_during_maneuver = true` (commit `1fae52fc`,
paired 256-case A/B recorded in ADRs 0055/0088). Aligned the docstring in
`src/python/src/navigation/core_navigator/navigator.py:1221-1226` and updated
`src/python/tests/unit/test_core_navigator_router_during_maneuver.py` so
`flag=None` checks the shipped ON default while `flag=False` explicitly
overrides OFF (guarding wheel isolation). Verified
`cd src/python && pixi run -e dev pytest tests/unit/test_core_navigator_router_during_maneuver.py -q`
(`4 passed in 1.27s`).
