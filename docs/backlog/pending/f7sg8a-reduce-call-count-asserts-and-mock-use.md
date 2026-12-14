---
title: Reduce call-count asserts and mock use
priority: p2
section: vtitan
topics:
    - mocks
    - python
---
About 100 assert lines check calls and 18 files use mocks.

Action: Same pattern as ralvafi: assert on results and state, and keep mocks at the transport and clock boundaries.

Acceptance: Call-count asserts fall by half and mock files drop accordingly.
