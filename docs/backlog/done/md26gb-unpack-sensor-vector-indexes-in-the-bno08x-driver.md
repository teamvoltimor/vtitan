---
title: Unpack sensor vector indexes in the BNO08x driver
priority: p3
section: vtitan
topics:
    - refactor
    - sensors
---
The hardcoded-index audit found sensor vectors indexed by position in `src/python/src/hardware/imu/bno08x/i2c_base.py`:

- `85-115` — `accel[0..2]`, `gyro[0..2]` and `mag[0..2]` map to `x/y/z`; unpack once or construct from a typed vector already used by the readings.
- `145-161` — `euler[0..2]` maps to `pitch/roll/yaw` and `linear[0..2]` to `x/y/z`; use named unpacking or reading constructors.

Done when each reading path uses named components and the Python tests pass. Leave device register offsets and ordinary first/last access as they are.

## Done 2026-12-16

Unpacked accelerometer, gyroscope, magnetometer, Euler and linear acceleration vectors into named components; `py_compile` passes.
