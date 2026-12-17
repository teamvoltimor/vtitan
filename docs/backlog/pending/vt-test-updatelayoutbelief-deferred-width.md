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
