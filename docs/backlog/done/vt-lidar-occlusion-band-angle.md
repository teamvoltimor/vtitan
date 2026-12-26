---
title: Update the chassis-occlusion band test to the 120-160 degree robot frame
priority: p1
section: vtitan
topics:
    - sweep
    - python
    - test-drift
---
`test_sim_lidar_sensor_model.py:68,73,89,100` checks band 25-60 degrees expecting 68.9% dropout, but the config moved occlusion bands to 120-160 degrees in robot frame (`src/config/navigation/simulation/simulation.toml:86-90`). Observed in-band dropout is 9.6% with 0 sub-floor returns. Test the configured band.

Acceptance: Both occlusion tests use the configured 120-160 degree band and pass.

Filed from ralvaskills#v3hk8c triage, 2026-12-17.

Done (2026-12-26):
- Updated `src/python/tests/unit/test_sim_lidar_sensor_model.py` lines 68 and 89 from 25-60 deg to the configured 120-160 deg band (`src/config/navigation/simulation/simulation.toml:86-87`).
- Verified `tests/unit/test_sim_lidar_sensor_model.py` passes in the 7-file pytest run (181 passed, 0 failed).
