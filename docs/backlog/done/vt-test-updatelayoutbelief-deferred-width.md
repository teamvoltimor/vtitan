---
title: Fix TestUpdateLayoutBelief for DeferredWidthBelief
priority: p1
section: vtitan
topics:
    - sweep
    - python
    - test-bug
---
`test_navigation_node_blind.py:634` expects True, but `DeferredWidthBelief.update` returns `changed=False` on the first/adopt update (`deferred_width_belief.py:84-91`) and the mocked `observe` mutates nothing. Make the test drive two updates or observe a real change.

Acceptance: TestUpdateLayoutBelief passes for the right reason.

Filed from ralvaskills#v3hk8c triage, 2026-12-17.

Done (2026-12-26):
- Updated `tests/ros2/test_navigation_node_blind.py` (`test_a_settled_estimate_replans_and_repoints_the_localizer`) to prime `DeferredWidthBelief` with the initial prior update (asserting `False`), mark non-current sections observed (`NORTH`, `EAST`), and assert the second gated update returns `True` and calls `set_believed_walls` + `replace_path`.
- Verified passing in the 7-file pytest run (181 passed, 0 failed).
