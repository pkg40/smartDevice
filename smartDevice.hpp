/* ************************************************************************************
  * smartDevice.hpp
  ************************************************************************************
  * Generic Device Abstraction Layer for Controlled Devices (Motors, Reels, etc.)
  * Template-based implementation supporting any numeric type for setpoint/actual.
  ************************************************************************************
  * Copyright (c)       2019-2025 Peter K Green            - pkg40@yahoo.com
  ************************************************************************************
  * Permission is hereby granted, free of charge, to any person obtaining a copy of
  * this software and associated documentation files (the "Software"), to deal in
  * the Software without restriction, including without limitation the rights to use,
  * copy, modify, merge, publish, distribute, sublicense, and/or sell copies of the
  * Software, and to permit persons to whom the Software is furnished to do so,
  * subject to the following conditions:
  *
  * The above copyright notice and this permission notice shall be included in all
  * copies or substantial portions of the Software.
  *
  * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR IMPLIED,
  * INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY, FITNESS FOR A
  * PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE AUTHORS OR COPYRIGHT
  * HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION OF
  * CONTRACT, TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE
  * OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.
  ************************************************************************************
  *
  * ============================================================================
  * OVERVIEW
  * ============================================================================
  *
  * smartDevice<T> is the core abstraction for any controllable device in the
  * MotorController framework. It manages:
  *
  *   - Setpoint (SP): Desired target value (user input)
  *   - Actual Point (AP): Current measured position (sensor feedback)
  *   - Calibration limits: Hardware-enforced min/max bounds
  *   - User limits: Adjustable min/max within calibration bounds
  *   - Motion state: Tracking direction and movement status
  *
  * Class Hierarchy:
  *
  *     autoDevice<T>
  *         │
  *         ├── smartDevice<T>           ← Generic controlled device
  *         │       │
  *         │       ├── reelDriver      ← Downrigger reel control
  *         │       ├── motorDevice     ← Generic motor control
  *         │       └── ovenDevice      ← Temperature control
  *         │
  *         └── (other autoDevice specializations)
  *
  * ============================================================================
  * KEY CONCEPTS
  * ============================================================================
  *
  * 1. Dual Limit System:
  *    - Calibration limits: Absolute hardware bounds (e.g., physical stops)
  *    - User limits (minSP/maxSP): Adjustable within calibration bounds
  *
  *        |<-------- Calibration Range -------->|
  *        [CalMin]...[MinSP]=====[MaxSP]...[CalMax]
  *                    ^           ^
  *                    User-adjustable setpoint range
  *
  * 2. Motion Tracking:
  *    - mtHOLD: Device stationary
  *    - mtUP:   Moving toward higher values
  *    - mtDOWN: Moving toward lower values
  *    - wasInMotion: Sticky flag for detecting motion completion
  *
  * 3. Scaling and Offset:
  *    - deviceScale: Multiplier for display/UI conversion
  *    - deviceOffset: Additive offset for display zero-point
  *
  * ============================================================================
  * USAGE EXAMPLE
  * ============================================================================
  *
  *     smartDevice<int> motor;
  *     motor.initialize(300, 0);        // Max=300, Min=0
  *     motor.putCalibrationMax(350);    // Hardware can go to 350
  *     motor.putCalibrationMin(-10);    // Hardware can go to -10
  *
  *     motor.putSetPoint(150);          // Set target
  *     if (motor.getDeviceInMotion()) {
  *         // Motor moving toward setpoint
  *     }
  *     motor.putActPoint(readEncoder()); // Update from sensor
  *
  * ============================================================================
  * TEMPLATE PARAMETER
  * ============================================================================
  *
  * T: Numeric type for position values
  *    - int: Integer positions (encoder counts, steps)
  *    - float: Floating-point positions (temperature, voltage)
  *
  ************************************************************************************/
#pragma once

#include <Arduino.h>
#include "autoDevice.hpp"
#include <logger.hpp>
#include <eepromAddressDefinitions.h>
// Do not include commonConfigManager.hpp here — it pulls externalObjects → display →
// baseDisplay.hpp → smartDevice.hpp while this file is still parsing (#pragma once skips
// baseDisplay), which breaks Menu / smartServo / template smartDevice. Use .cpp for GETM/PUTM.

/* =====================================================================================
 * TODO(smartDevice roadmap)
 * - Audit LOG_* format strings for template T (int vs float); prefer double casts.
 * - Clarify putDeviceInMotion vs getDeviceWasInMotion (sticky vs last-sample semantics).
 * - autoDevice: float setpoints still flow through int _autoTarget in ramps; revisit if needed.
 * - Optional: split sensor stack (movingAverage, quadrature) into smaller libs.
 * ===================================================================================== */

// ============================================================================
// Default Device Configuration Constants
// ============================================================================
constexpr int  DEFAULT_DEVICEMAX=220;     ///< Default upper limit for device value
constexpr int  DEFAULT_DEVICEMIN=0;       ///< Default lower limit for device value
constexpr int  DEFAULT_DEVICESTEP=1;      ///< Default step size for incremental changes
constexpr int  DEVICESTEP_MAX=50;         ///< Default step size for incremental changes
constexpr int  DEFAULT_DEVICEOFFSET=0;    ///< Default offset applied to display values
constexpr int  DEFAULT_DEVICESCALE=1;     ///< Default scale factor for display values
constexpr int  NUMSTOPS=10;               ///< Number of preset stop positions

/**
 * @enum motionType_t
 * @brief Direction of device motion
 * 
 * Used to track which direction the device is moving or if it's stationary.
 * This enables the control system to detect motion completion events.
 */
typedef enum {
    mtHOLD,  ///< Device is stationary (at setpoint or stopped)
    mtDOWN,  ///< Device moving toward lower values (decreasing)
    mtUP     ///< Device moving toward higher values (increasing)
} motionType_t;

/**
 * @class smartDevice
 * @brief Template class for controllable devices with setpoint/actual tracking
 * @tparam T Numeric type for position values (int, float, etc.)
 * 
 * Extends autoDevice with full device control capabilities including:
 * - Setpoint management with clamping to calibration limits
 * - Motion state tracking (direction, in-motion, was-in-motion flags)
 * - Dual limit system (calibration vs user-adjustable)
 * - Scaling and offset for display conversion
 * - Preset stop positions for quick access
 * 
 * Thread Safety:
 *   - NOT thread-safe; synchronize access if called from ISR or tasks
 *   - Setpoint changes should be made only from main loop
 * 
 * @see autoDevice for base class functionality
 * @see reelDriver for specialized reel implementation
 */
template <class T>
class smartDevice : public autoDevice<T> {

 private:
    // ========================================================================
    // Device State Flags
    // ========================================================================
    
    bool            _deviceOn = false;   ///< True if device is enabled/powered
    bool            _deviceInMotion = false;     ///< True while device is moving
    bool            _deviceWasInMotion = false;  ///< Sticky: true once motion detected
    bool            _isChanged = false;  ///< True if state changed since last check
    motionType_t    _motion = mtHOLD;    ///< Current motion direction
    uint8_t         _numStops=NUMSTOPS;   ///< Number of preset stop positions

    float       _deviceScale;

    T       _deviceLimit=DEFAULT_DEVICEMAX; 
    T       _deviceOffset=DEFAULT_DEVICEOFFSET;
    T       _deviceStepsize=DEFAULT_DEVICESTEP;
    T       _calibrationMin=DEFAULT_DEVICEMIN;  // Hardware minimum limit (for clamping)
    T       _calibrationMax=DEFAULT_DEVICEMAX;  // Hardware maximum limit (for clamping)
    T       _minSP, _maxSP;                      // User-adjustable setpoint limits
    T       _lastSetPoint, _setPoint;
    T       _lastActPoint = (T) 0; 
    T       _trend = (T) 0;
    T       _actPoint = (T) 0;
    T       _lastEmpiricalPoint = (T) 0; 
    T       _empiricalPoint = (T) 0; 
    T       _spOffset {0};
    T       _spStepsize = {1};

//    GENERATE_EEPROM_INDEX_MAP();
    T       _state[static_cast<int>(setpoints::MAXINDEX)];
    T       _calibration[static_cast<int>(calibration::MAXINDEX)];

    unsigned long _baseTime;

public:
    smartDevice();
    ~smartDevice() = default;

void initialize(T=DEFAULT_DEVICEMAX, T=DEFAULT_DEVICEMIN);

unsigned long getBaseTime();
    bool    getisChanged();
    bool    getDeviceOn();
    bool    getDeviceInMotion();
    bool    getDeviceWasInMotion();

    motionType_t getMotionType();
    void         putMotionType(motionType_t);

    T     getSetPoint();
    T     getLastSetPoint();
    T     getStepsize();
    T     getOffset();
    float getScaleFactor();
    T     getLimit();
    T     getMinSP();
    T     getMaxSP();
    T     getLastMaxSP();
    void    putMaxSP(T);
    bool    putUserMax(T);
    void    putMinSP(T);
    
    // Hardware calibration limits (used for clamping)
    T     getCalibrationMin();
    T     getCalibrationMax();
    void    putCalibrationMin(T);
    void    putCalibrationMax(T);

    void    putBaseTime(unsigned long);
    void    putisChanged(bool);
    void    putDeviceOn(bool);
    bool    putDeviceInMotion(bool);

    bool    putSetPoint(T, bool = false);
    bool    putLastSetPoint(T);
    void    putStepsize(T);
    void    putOffset(T);
    void    putScaleFactor(float);
    void    putLimit(T);

//* read actual (isActPoint name is historical; returns current AP)
    T       getActPoint();
    T       isActPoint();
    T       getLastActPoint();
    T       getEmpiricalPoint() ;
    T       getLastEmpiricalPoint();
    bool    putActPoint(T);
    void    putLastActPoint(T);

    // Legacy motor-controller hook: PWM / H-bridge / servo update each loop (see motorControllerApp).
    void    moveMotor(bool enable);
};