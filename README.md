# smartDevice

Generic device abstraction layer for controlled actuators (motors, reels, ovens, etc.) in the MotorController framework.  Provides setpoint/actual-point management, dual-limit enforcement, motion state tracking, and an autonomous sequencer for multi-step operations.

## Class Hierarchy

```
autoDevice<T>
    └── smartDevice<T>         ← generic setpoint/actualpoint device
            ├── reelDriver     ← downrigger reel
            ├── motorDevice    ← generic motor
            └── ovenDevice     ← temperature controller

sensorDevice                   ← polling sensor with moving average
    └── (rotary encoder adapters etc.)

movingAverage                  ← rolling-average filter (up to 16 samples)
```

## Features

- Dual limit system: hardware calibration bounds + adjustable user setpoint bounds
- Motion state tracking (`mtHOLD`, `mtUP`, `mtDOWN`, `wasInMotion` sticky flag)
- `autoDevice` sequencer — 20-step recipe execution with slope, ramp, and hold timing
- `sensorDevice` — generic analog sensor with `movingAverage` smoothing
- Template parameter `T` supports `int`, `float`, or any numeric type

See [USERS_GUIDE.md](USERS_GUIDE.md) for full documentation.
