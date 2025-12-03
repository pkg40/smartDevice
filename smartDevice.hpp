/* ************************************************************************************
  * smartDevice.h
  ************************************************************************************
  * Copyright (c)       2019-2020 Peter K  Green            - pkg40@yahoo.com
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
  ************************************************************************************/
#pragma once

#include <Arduino.h>
#include "autoDevice.hpp"
#include <logger.hpp>

constexpr int  DEFAULT_DEVICEMAX=220;
constexpr int  DEFAULT_DEVICEMIN=0;
constexpr int  DEFAULT_DEVICESTEP=1;
constexpr int  DEFAULT_DEVICEOFFSET=0;
constexpr int  NUMSTOPS=10;

typedef enum {mtHOLD, mtDOWN, mtUP} motionType_t;

template <class T>
class smartDevice : public autoDevice<T> {

 private:

    bool            _deviceOn; 
    bool            _deviceInMotion = false;
    bool            _deviceWasInMotion = false;
    bool            _isChanged;
    motionType_t    _motion;
    uint8_t         _numStops=NUMSTOPS;

    float       _deviceScale;

    T       _deviceLimit=DEFAULT_DEVICEMAX; 
    T       _deviceOffset=DEFAULT_DEVICEOFFSET;
    T       _deviceStepsize=DEFAULT_DEVICESTEP;
    T       _minSP, _maxSP;
    T       _lastSetPoint, _setPoint;
    T       _lastActPoint = (T) 0; 
    T       _trend = (T) 0;
    T       _actPoint = (T) 0;
    T       _lastEmpiricalPoint = (T) 0; 
    T       _empiricalPoint = (T) 0; 
    T       _spOffset {0};
    T       _spStepsize = {1};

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
    void    putMaxSP(T);
    void    putMinSP(T);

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

//* read actual
    T       isActPoint() ;
    T       getLastActPoint();
    T       getEmpiricalPoint() ;
    T       getLastEmpiricalPoint();
    bool    putActPoint(T);
    void    putLastActPoint(T);
};