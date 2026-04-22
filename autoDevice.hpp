/* ************************************************************************************
 * autoDevice.hpp
 ************************************************************************************
 * Autonomous sequencer for multi-step device control operations
 ************************************************************************************
 * Copyright (c)       2016-2025 Peter K Green            - pkg40@yahoo.com
 ************************************************************************************
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in
 * all copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 * SOFTWARE.
 * ********************************************************************************************/
#pragma once

#include <Arduino.h>
#include <PKG_timers.hpp>
#include <cstdint>
#include <logger.hpp>

//* autoDevice Class. Base class for building sequential controller
#define NUM_AUTO_STEPS 20
#ifndef SECONDS
#define SECONDS 1000
#endif

typedef enum { AUTO_TYPE_SIMPLE, AUTO_TYPE_RECIPE, AUTO_TYPE_MAX } autoType_t;
typedef enum {
  AUTO_TIMER0,
  AUTO_TIMER1,
  AUTO_TIMER3,
  AUTO_TIMERMAX
} autoTimer_t;
typedef enum {
  AUTOSTATUS_RUNNING,
  AUTOSTATUS_OUTOFSTEPS,
  AUTOSTATUS_LAST,
  AUTOSTATUS_ERROR,
  AUTOSTATUS_MAX
} autoStatus_t;

#ifndef  binSECONDS
  constexpr uint32_t binSECONDS = 0x400;
#endif

constexpr float DEF_AUTOSLOPE = 1.0;   //* degrees/second
constexpr uint32_t   DEF_AUTORAMP  = 1;     //* seconds
constexpr uint32_t   DEF_AUTOHOLD  = 0;     //* seconds
constexpr uint32_t   DEF_AUTOPERIOD = 60;    //* seconds
constexpr uint8_t       DEF_AUTOTYPE   = 0;    //* type
constexpr int DEF_AUTOREPEATS = 1;
constexpr int MAX_AUTOREPEATS = 1000;

template <typename T> struct entry_t {
  //    int     iSp = {-5};
//  float fSp;
  T setPt;
  int rampT;
  //    float   slope;
  int holdT;
};

// class myTimer _tickTimer(SECONDS);
template <typename T>
class autoDevice {

private:
  // Helper method to safely clamp array indices with optional debug logging
  int safeIndex(int index) const {
    #ifdef DEBUG_BOUNDS
    if (index < 0 || index >= NUM_AUTO_STEPS) {
      LOG_DEBUG(LOG_CAT_MOTOR, "Index %d clamped to bounds [0, %d]", index, NUM_AUTO_STEPS-1);
    }
    #endif
    if (index < 0) return 0;
    if (index >= NUM_AUTO_STEPS) return NUM_AUTO_STEPS - 1;
    return index;
  }

  uint8_t   _autoCount{0};
  T         _autoSetpoint{0};
  int       _autoTarget{0};
  bool      _autoIsChanged{false};
  bool      _inAuto{false};
  float     _autoSlope{DEF_AUTOSLOPE}; //* degrees/second
  int       _autoRamp{DEF_AUTORAMP};
  int       _autoHold{DEF_AUTOHOLD};
  int       _autoType{DEF_AUTOTYPE};
  int       _autoSteps{NUM_AUTO_STEPS};
  int       _autoRepeats{DEF_AUTOREPEATS};
  int       _repeatCount{0};
  bool      _zeroStepWarningIssued{false};

  unsigned long     _autoTime{0};
  unsigned long     _autoTimeMillis{0};
  unsigned long     _autoStartTime{0};
  unsigned long     _autoStartTimeMillis = millis();
  unsigned long     _autoPeriod{DEF_AUTOPERIOD};

  unsigned long _remoteTime[AUTO_TIMERMAX];

  entry_t<T> _autoTable[NUM_AUTO_STEPS];

public:
  autoDevice() { ; }
  ~autoDevice() { ; }

  int autoLoopSimple(uint8_t, bool = false);
  int autoLoop(bool = false);
  void autoInitializeSimple(bool = false);
  void autoInitialize(float = 0, bool = false);
  float calculateSlope(int, bool = false);

  void synchAutoTime(int);

  int getRepeatCount();
  void putRepeatCount(int);

  void putAutoType(int);
  int getAutoType();

  void putAutoCount(int);
  int getAutoCount();

  void putAutoTime(unsigned long);
  unsigned long getAutoTime();
  /** Same units as getAutoPeriod / getAutoTime, from millis (smooth between autoLoop ticks). */
  unsigned long getAutoElapsedBins() const;

  void putAutoTimeMillis(unsigned long);
  unsigned long getAutoTimeMillis();

  void putAutoStartTime(unsigned long);
  unsigned long getAutoStartTime();

  void putAutoStartTimeMillis(unsigned long);
  unsigned long getAutoStartTimeMillis();

  void putAutoPeriod(int period);
  int getAutoPeriod();

  void putAutoSteps(int steps);
  int getAutoSteps();

  void putAutoRepeats(int repeats);
  int getAutoRepeats();

  void putAutoSetPoint(T); //* Update autoTable setpoint entry
  void putAutoSetPoint(T, int); //* Update autoTable setpoint entry at specific index
  T getAutoSetPoint(int); //* get autoTable setPoint entry (alias for compatibility)
  T getAutoSetPoint(); //* get current auto setpoint

  void putAutoRamp(int, int); //* update autoTable ramp time entry
  void putAutoRamp(int);      //* update autoTable ramp time entry
  int getAutoRamp(int);       //* get autoTable ramp time entry
  int getAutoRamp();          //* get auto Ramp time

  void putAutoHold(int, int i); //* update autoTable[i] hold time entry
  void putAutoHold(int);      //* get autoTable hold time entry
  int getAutoHold(int i);       //* get autoTable[i] hold time entry
  int getAutoHold();          //* get auto hold time

  int _lastSP, _SP;

  void putAutoActive(bool flag = true)  { _inAuto = flag; };
  bool getAutoActive()      { return (_inAuto); };

  void putAutoIsChanged(bool);
  bool getAutoIsChanged();
  bool inAuto();
  void stopAuto();

  void putAutoSlope(float);
  float getAutoSlope();

  void loadAutoRecipe();
};