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

Done (2026-12-26):
- Removed the stale `@pytest.mark.xfail(..., strict=True)` marker on `test_degenerate_approach_never_hits_a_wall_or_the_inner_block` in `src/python/tests/unit/test_parking.py`.
- Verified all 4 cases pass with 0 XPASS in the 7-file pytest run (181 passed, 0 failed).
