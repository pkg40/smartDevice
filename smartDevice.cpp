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
VERBOSE (Serial.print("initializing smartDevice, max="); Serial.print(_maxSP); 
         Serial.print(" min="); Serial.println(_minSP);)
};

template <class T> T    smartDevice<T>::getSetPoint() { return (_setPoint); };
template <class T> T    smartDevice<T>::getLastSetPoint() { return (_lastSetPoint); };
template <class T> bool smartDevice<T>::putSetPoint(T sp, bool verbose) {
    bool retVal;

    VERBOSE( { if (verbose) {Serial.print("putSetPoint - "); Serial.println(sp); }})

    _lastSetPoint=_setPoint;
    if (sp >= _maxSP) {
        _setPoint=sp;
        retVal = true;
    }
    else {
        _setPoint=_maxSP;
        retVal = false;
    }
    if (_setPoint != _lastSetPoint) { 
        _isChanged=true; 
    }
    return (retVal);
};
    

template <class T> bool smartDevice<T>::putLastSetPoint(T sp) {
    if (sp < _deviceLimit) {
        _lastSetPoint=sp;
        return(true);
    }
    else {
        _lastSetPoint=0; 
        return(false);
    }
};

template <class T> T    smartDevice<T>::getOffset() { return (_deviceOffset); };
template <class T> float    smartDevice<T>::getScaleFactor() { return (_deviceScale); };
template <class T> T    smartDevice<T>::getStepsize() { return (_deviceStepsize); };
template <class T> T    smartDevice<T>::getLimit() { return (_deviceLimit); };
template <class T> T    smartDevice<T>::getMinSP() { return (_minSP); };
template <class T> T    smartDevice<T>::getMaxSP() { return (_maxSP); };
template <class T> bool smartDevice<T>::getisChanged() { return (_isChanged); };
template <class T> unsigned long smartDevice<T>::getBaseTime() { return (_baseTime); };

template <class T> void smartDevice<T>::putOffset(T offset) { _deviceOffset = offset; };
template <class T> void smartDevice<T>::putScaleFactor(float scale) { _deviceScale = scale; };
template <class T> void smartDevice<T>::putStepsize(T step) { _deviceStepsize = step; };
template <class T> void smartDevice<T>::putLimit(T limit) { _deviceLimit = limit; };
template <class T> void smartDevice<T>::putisChanged(bool is) { _isChanged=is; };
template <class T> void smartDevice<T>::putBaseTime(unsigned long time) { _baseTime=time; };

template <class T> void smartDevice<T>::putDeviceOn(bool is) { _deviceOn=is; };
template <class T> bool smartDevice<T>::getDeviceOn() { return(_deviceOn); };

template <class T> bool smartDevice<T>::putDeviceInMotion(bool is) { 
    _deviceWasInMotion=_deviceInMotion; 
    _deviceInMotion=is; 
    return (_deviceWasInMotion );
};
template <class T> bool smartDevice<T>::getDeviceInMotion() { return(_deviceInMotion); };
template <class T> bool smartDevice<T>::getDeviceWasInMotion() { return(_deviceWasInMotion); };

template <class T> T    smartDevice<T>::isActPoint() { return (_actPoint); }
template <class T> T    smartDevice<T>::getLastActPoint() { return (_lastActPoint); }
template <class T> T    smartDevice<T>::getEmpiricalPoint() { return (_empiricalPoint); }
template <class T> T    smartDevice<T>::getLastEmpiricalPoint() { return (_lastEmpiricalPoint); }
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