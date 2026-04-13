/* ************************************************************************************
  * smartDevice.cpp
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
#include "smartDevice.hpp"

template <class T>  smartDevice<T>::smartDevice() {};

template <class T>  void smartDevice<T>::initialize(T max, T min) {
    _maxSP = max;
    _minSP = min;
    _calibrationMax = max;
    _calibrationMin = min;
    _deviceLimit = max;
    _setPoint = min;
    _lastSetPoint = min;
    LOG_INFO(LOG_CAT_SYSTEM,
             "initializing smartDevice: user max=%f min=%f, cal max=%f min=%f",
             static_cast<double>(_maxSP),
             static_cast<double>(_minSP),
             static_cast<double>(_calibrationMax),
             static_cast<double>(_calibrationMin));
};

template <class T> T    smartDevice<T>::getSetPoint() { 
    return (_setPoint); 
};
template <class T> T    smartDevice<T>::getLastSetPoint() { return (_lastSetPoint); };
template <class T> bool smartDevice<T>::putSetPoint(T requestedSetpoint, bool verbose) {
    LOG_INFO(LOG_CAT_SYSTEM, "putSetPoint: requested=%d, verbose=%d, current=%d (calibration: min=%d, max=%d; setpoint: min=%d, max=%d)\n",
                  static_cast<int>(requestedSetpoint), static_cast<int>(verbose), static_cast<int>(_setPoint),
                  static_cast<int>(_calibrationMin), static_cast<int>(_calibrationMax),
                  static_cast<int>(_minSP), static_cast<int>(_maxSP));
    _lastSetPoint = _setPoint;

    T clampedValue = requestedSetpoint;
    // Clamp to hardware calibration limits (NOT user setpoint limits)
    if (clampedValue > _calibrationMax) {
        clampedValue = _calibrationMax;
    }
    if (clampedValue < _calibrationMin) {
        clampedValue = _calibrationMin;
    }

    _setPoint = clampedValue;
//    LOG_INFO(LOG_CAT_SYSTEM, "putSetPoint: applied=%d\n", (int)_setPoint);

    if (_setPoint != _lastSetPoint) {
        _isChanged = true;
    }

    return (clampedValue == requestedSetpoint);
};
    

template <class T> bool smartDevice<T>::putLastSetPoint(T requestedSetpoint) {
    if (requestedSetpoint <= _deviceLimit) {
        _lastSetPoint = requestedSetpoint;
        return true;
    }

    _lastSetPoint = static_cast<T>(0);
    return false;
};

template <class T> T    smartDevice<T>::getOffset() { return (_deviceOffset); };
template <class T> float    smartDevice<T>::getScaleFactor() { return (_deviceScale); };
template <class T> T    smartDevice<T>::getStepsize() { return (_deviceStepsize); };
template <class T> T    smartDevice<T>::getLimit() { return (_deviceLimit); };
template <class T> T    smartDevice<T>::getMinSP() { return (_minSP); };
template <class T> T    smartDevice<T>::getMaxSP() { return (_maxSP); };
template <class T> void smartDevice<T>::putMaxSP(T max) { _maxSP = max; };
template <class T> void smartDevice<T>::putMinSP(T min) { _minSP = min; };

// Hardware calibration limits (used for clamping)
template <class T> T    smartDevice<T>::getCalibrationMin() { return (_calibrationMin); };
template <class T> T    smartDevice<T>::getCalibrationMax() { return (_calibrationMax); };
template <class T> void smartDevice<T>::putCalibrationMin(T min) { _calibrationMin = min; };
template <class T> void smartDevice<T>::putCalibrationMax(T max) { _calibrationMax = max; };

template <class T> bool smartDevice<T>::getisChanged() { return (_isChanged); };
template <class T> unsigned long smartDevice<T>::getBaseTime() { return (_baseTime); };

template <class T> void smartDevice<T>::putOffset(T offset) { _deviceOffset = offset; };
template <class T> void smartDevice<T>::putScaleFactor(float scale) { _deviceScale = scale; };
template <class T> void smartDevice<T>::putStepsize(T step) {
    if (step == static_cast<T>(0)) {
        _deviceStepsize = DEFAULT_DEVICESTEP;
    } else if (step > 0) {
        _deviceStepsize = step;
    } else {
        _deviceStepsize = -step;
    }
};
template <class T> void smartDevice<T>::putLimit(T limit) {
    _deviceLimit = limit;
    _maxSP = limit;
    if (_setPoint > _maxSP) {
        _setPoint = _maxSP;
    }
};
template <class T> void smartDevice<T>::putisChanged(bool changedFlag) { _isChanged = changedFlag; };
template <class T> void smartDevice<T>::putBaseTime(unsigned long time) { _baseTime=time; };

template <class T> void smartDevice<T>::putDeviceOn(bool enabled) { _deviceOn = enabled; };
template <class T> bool smartDevice<T>::getDeviceOn() { return(_deviceOn); };

template <class T> bool smartDevice<T>::putDeviceInMotion(bool inMotion) { 
    _deviceWasInMotion=_deviceInMotion; 
    _deviceInMotion=inMotion; 
    return (_deviceWasInMotion );
};
template <class T> bool smartDevice<T>::getDeviceInMotion() { return(_deviceInMotion); };
template <class T> bool smartDevice<T>::getDeviceWasInMotion() { return(_deviceWasInMotion); };

template <class T> motionType_t smartDevice<T>::getMotionType() { return _motion; }

template <class T> void smartDevice<T>::putMotionType(motionType_t m) { _motion = m; }

template <class T> T smartDevice<T>::getLastMaxSP() { return _maxSP; }

template <class T> T    smartDevice<T>::getActPoint() { return _actPoint; }

template <class T> T    smartDevice<T>::isActPoint() { return getActPoint(); }
template <class T> T    smartDevice<T>::getLastActPoint() { return (_lastActPoint); }
template <class T> T    smartDevice<T>::getEmpiricalPoint() { return (_empiricalPoint); }
template <class T> T    smartDevice<T>::getLastEmpiricalPoint() { return (_lastEmpiricalPoint); }
template <class T> bool smartDevice<T>::putUserMax(T value) { _maxSP= value; return(true); }; 
template <class T> bool smartDevice<T>::putActPoint(T value) { 
    if (value != _actPoint) {
//        _lastActPoint = _actPoint;
        _actPoint = value;
        return(true);
    }
    return(false);
};
template <class T> void smartDevice<T>::putLastActPoint(T value) { _lastActPoint = value; };

// *Solves linker problems for the likely variants of the template
template class smartDevice<int>;
template class smartDevice<float>;
template class smartDevice<long int>;