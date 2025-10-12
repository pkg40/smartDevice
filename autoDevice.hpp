/* ************************************************************************************
 * autoDevice.hpp
 ************************************************************************************
 * Autonomous sequencer
 ************************************************************************************
 * Copyright (c)       2016-2020 Peter K  Green            - pkg40@yahoo.com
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
 * ********************************************************************************************/
#pragma once

#include <Arduino.h>
#include <PKG_timers.hpp>

//* autoDevice Class. Base class for building sequential controller
#define NUM_AUTO_STEPS   20
#ifndef SECONDS
    #define SECONDS 1000
#endif

typedef enum { AUTO_TYPE_SIMPLE, AUTO_TYPE_RECIPE, AUTO_TYPE_MAX}     autoType_t;
typedef enum { AUTO_TIMER0, AUTO_TIMER1, AUTO_TIMER3, AUTO_TIMERMAX}  autoTimer_t;
typedef enum { AUTOSTATUS_RUNNING, AUTOSTATUS_OUTOFSTEPS, 
               AUTOSTATUS_LAST, AUTOSTATUS_ERROR, AUTOSTATUS_MAX}     autoStatus_t;

template <typename T>
struct  entry_t {
//    int     iSp = {-5};
    float   fSp;
    T       setPt;
    int     rampT;
//    float   slope;
    int     holdT;
}; 

//class myTimer _tickTimer(SECONDS);

class autoDevice {

    uint16_t    _autoCount    {1};  
    float       _autoSetpoint {0};
    int         _autoTarget     {0};
    bool        _autoIsChanged    {false};
    bool        _inAuto{false};
    float       _autoSlope    {0};                         //* degrees/second
    int         _autoRamp		    {0};
    int         _autoHold		    {0};
    int         _autoType           {0};

	unsigned long	_autoTime		    {0};
	unsigned long	_autoTimeMillis		    {0};
	unsigned long	_autoStartTime	    {0};
	unsigned long	_autoStartTimeMillis = millis();
    unsigned long   _autoPeriod         {0};

    unsigned long   _remoteTime[AUTO_TIMERMAX];
    
    entry_t<int>         _autoTable[NUM_AUTO_STEPS];

public:
    autoDevice() {;}
    ~ autoDevice() {;}

    int autoLoopSimple (uint8_t, bool = false);
    int autoLoop (bool = false);
    void autoInitializeSimple (bool = false);
    void autoInitialize (float = 0, bool = false);
    float calculateSlope(int, bool = false);

    void synchAutoTime(int);

    void putAutoType(int);
    int  getAutoType();

    void putAutoCount(int);
    int  getAutoCount();

    void putAutoTime(unsigned long);
    unsigned long  getAutoTime();

    void putAutoTimeMillis(unsigned long);
    unsigned long  getAutoTimeMillis();

    void putAutoStartTime(unsigned long);
    unsigned long  getAutoStartTime();

    void putAutoStartTimeMillis(unsigned long);
    unsigned long  getAutoStartTimeMillis();

void putAutoPeriod(int period);
int getAutoPeriod();

    void putAutoSetPoint(float,int);                //* Update autoTable setpoint entry
    void putAutoSetPoint(int,int);                  //* Update autoTable setpoint entry
    void putAutoSetPoint(float);                    //* Update autoSetpoint variable;

    float  getAutoSetPointF(int);                   //* get autoTable floating point setPoint entry
    float  getAutoSetPoint(int);                      //* get autoTable integer setPoint entry
    float  getAutoSetPoint();                         //* get _autoSetpoint variable

    void putAutoRamp(int,int);                      //* update autoTable ramp time entry
    void putAutoRamp(int);                          //* update autoTable ramp time entry
    int  getAutoRamp(int);                          //* get autoTable ramp time entry
    int  getAutoRamp();                             //* get auto Ramp time

    void putAutoHold(int,int);                      //* update autoTable hold time entry
    void  putAutoHold(int);                          //* get autoTable hold time entry
    int  getAutoHold(int);                          //* get autoTable hold time entry
    int  getAutoHold();                             //* get auto hold time

    int _lastSP, _SP;

    void putAutoIsChanged(bool);
    bool getAutoIsChanged();
    bool inAuto();

    void   putAutoSlope(float);
    float  getAutoSlope();

    void    loadAutoRecipe();
};