---
title: Remove or re-scope the stale parking strict xfail
priority: p1
section: vtitan
topics:
    - sweep
    - python
    - test-bug
---
`test_parking.py::test_degenerate_approach_never_hits_a_wall_or_the_inner_block` (4 params) fails with `XPASS(strict)` (`test_parking.py:377-390`): the controller now gives up after 401 frames without a wall hit (`parking/controller.py:225`). Remove the marker or assert the give-up outcome.

Acceptance: All four parking cases pass without a stale strict xfail.

Filed from ralvaskills#v3hk8c triage, 2026-12-17.
