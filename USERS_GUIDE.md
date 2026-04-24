# smartDevice — User Guide

## Overview

`smartDevice` is the core abstraction for any controlled device in the MotorController project.  It wraps:

- A **setpoint (SP)** — desired target value (commanded by the user or automatics)
- An **actual point (AP)** — current measured position (from sensor feedback)
- **Calibration limits** — hardware hard-stops (absolute bounds)
- **User limits** — operator-adjustable SP range within the calibration bounds
- **Motion state** — direction tracking and "was in motion" detection

---

## smartDevice\<T\> — Core Device

### Typical usage

```cpp
#include <smartDevice.hpp>

smartDevice<int> motor;
motor.initialize(300, 0);           // calibration max=300, min=0
motor.setUserLimits(10, 280);       // SP constrained to 10–280
motor.setSP(150);                   // command to mid-range
motor.setAP(0);                     // initial measured position = 0
```

### Setpoint / Actual-Point API

| Method | Description |
|--------|-------------|
| `initialize(max, min)` | Set calibration bounds |
| `setSP(value)` | Set desired setpoint (clamped to user limits) |
| `getSP()` | Read current setpoint |
| `setAP(value)` | Update measured actual position |
| `getAP()` | Read current actual position |
| `setUserLimits(min, max)` | Adjust SP bounds within calibration range |
| `getMinSP()` / `getMaxSP()` | Read current user limits |

### Limit hierarchy

```
[CalMin] ........ [MinSP] ======= [MaxSP] ........ [CalMax]
                   ^user adjustable SP range^
```

`setSP()` clamps to `[MinSP, MaxSP]`.  Calibration limits are enforced by the hardware driver layer.

### Motion state

```cpp
if (motor.isInMotion())   { /* moving */ }
if (motor.wasInMotion())  { /* just stopped — sticky until cleared */ }
motor.clearWasInMotion();
```

Motion states: `mtHOLD`, `mtUP` (SP > AP), `mtDOWN` (SP < AP).

---

## autoDevice\<T\> — Autonomous Sequencer

`autoDevice` extends `smartDevice` with a 20-step recipe engine.  Each step specifies a target setpoint, ramp time, and hold time.  The sequencer advances automatically once the hold expires.

```cpp
autoDevice<float> oven;
oven.addStep(100.0f, 60, 120);   // ramp to 100° in 60 s, hold 120 s
oven.addStep(200.0f, 60, 300);   // ramp to 200° in 60 s, hold 300 s
oven.addStep(  0.0f, 30, 0);     // cool to 0° in 30 s, no hold

oven.startAuto();

void loop() {
    oven.runAuto();     // call every tick to advance the sequencer
    if (oven.isDone()) Serial.println("Recipe complete");
}
```

### Sequencer states

| State | Meaning |
|-------|---------|
| `AUTOSTATUS_RUNNING` | Step in progress |
| `AUTOSTATUS_OUTOFSTEPS` | All steps executed |
| `AUTOSTATUS_LAST` | On the final step |
| `AUTOSTATUS_ERROR` | Invalid step or config error |

---

## sensorDevice — Analog Sensor

`sensorDevice` wraps a raw analog reading with optional moving-average smoothing.

```cpp
#include <sensorDevice.hpp>

sensorDevice depthSensor(100.0f, 0.0f, SENSOR1);   // max, min, id

void loop() {
    float raw = analogRead(DEPTH_PIN) * SCALE;
    depthSensor.update(raw);
    float smoothed = depthSensor.getValue();
}
```

---

## movingAverage — Rolling Filter

Standalone rolling-average filter for any float signal:

```cpp
movingAverage avg(8);   // 8-sample window
avg.init();

void loop() {
    float raw = readSensor();
    if (avg.compute(raw)) {
        float smoothed = avg.getOutput();
    }
}
```

`compute()` returns `true` once the buffer is fully primed (after the first `N` calls).

---

## Troubleshooting

| Symptom | Cause | Fix |
|---------|-------|-----|
| `setSP()` has no effect at limits | User limits clamping | Check `setUserLimits()` bounds |
| Sequencer never advances | `runAuto()` not called in loop | Call `oven.runAuto()` every iteration |
| `movingAverage` returns stale value | `compute()` not called | Feed sensor value every loop tick |
| `wasInMotion` stuck high | Not cleared after handling | Call `clearWasInMotion()` after detecting stop |
