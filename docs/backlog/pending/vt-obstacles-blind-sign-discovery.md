---
title: Fix blind sign discovery accuracy and colour
priority: p1
section: vtitan
topics:
    - sweep
    - python
    - product-bug
---
`test_obstacles_challenge_sim.py:400-405`: scenarios 0000/0006/0007/0013/0015 discover signs 11-60 cm off or with the wrong colour. Improve discovery and class/colour mapping.

Acceptance: All five blind sign discovery cases find the right sign and colour.

Filed from ralvaskills#v3hk8c triage, 2026-12-17.
