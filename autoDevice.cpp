/* ************************************************************************************
 * autoDevice.cpp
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

#include "autoDevice.hpp"

//class myTimer _tickTimer(SECONDS);

void autoDevice::putAutoSetPoint(int value, int index)
{
    _autoTable[index].iSp = value;
    _autoTable[index].fSp = static_cast<float>(value);
    _autoTable[index].setPt = value;
};
void autoDevice::putAutoSetPoint(float value, int index)
{
    _autoTable[index].fSp = value;
    _autoTable[index].iSp = static_cast<int>(value);
    _autoSetpoint = _autoTable[index].setPt = value;
};
void autoDevice::putAutoSetPoint(float value) { _autoSetpoint = _autoTable[0].setPt = value; };
float autoDevice::getAutoSetPoint() { return (_autoSetpoint); };
float autoDevice::getAutoSetPoint(int index) { return (_autoTable[index].setPt); };
float autoDevice::getAutoSetPointF(int index) { return (_autoTable[index].fSp); };

void autoDevice::putAutoRamp(int value) { _autoRamp = _autoTable[0].rampT = value; };
void autoDevice::putAutoRamp(int value, int index) { _autoRamp = _autoTable[index].rampT = value; };
int autoDevice::getAutoRamp() { return (_autoRamp); };
int autoDevice::getAutoRamp(int index) { return (_autoTable[index].rampT); };

void autoDevice::putAutoHold(int value, int index) { _autoHold = _autoTable[index].holdT = value; };
void autoDevice::putAutoHold(int value) { _autoHold = _autoTable[0].holdT = value; };
int autoDevice::getAutoHold(int index) { return (_autoTable[index].holdT); };
int autoDevice::getAutoHold() { return (_autoHold); };

void autoDevice::putAutoPeriod(int period) { (_autoPeriod = period); };
int autoDevice::getAutoPeriod() { return (_autoPeriod); };

void autoDevice::putAutoType(int value) { _autoType = value; };
int autoDevice::getAutoType() { return (_autoType); };

void autoDevice::putAutoCount(int value) { _autoCount = value; };
int autoDevice::getAutoCount() { return (_autoCount); };

void autoDevice::putAutoTime(unsigned long value) { _autoTime = value; };
unsigned long autoDevice::getAutoTime() { return (_autoTime); };

void autoDevice::putAutoTimeMillis(unsigned long value) { _autoTimeMillis = value; };
unsigned long autoDevice::getAutoTimeMillis() { return (_autoTimeMillis); };

void autoDevice::putAutoStartTime(unsigned long value) { _autoStartTime = value; };
unsigned long autoDevice::getAutoStartTime() { return (_autoStartTime); };

void autoDevice::putAutoStartTimeMillis(unsigned long value) { _autoStartTimeMillis = value; };
unsigned long autoDevice::getAutoStartTimeMillis() { return (_autoStartTimeMillis); };

void autoDevice::putAutoIsChanged(bool flag) { _autoIsChanged = flag; };
bool autoDevice::getAutoIsChanged() { return (_autoIsChanged); };

bool autoDevice::inAuto() { return (_inAuto); };

void autoDevice::autoInitializeSimple(bool verbose)
{
    _autoCount = 1;
    _autoStartTimeMillis = millis();
    _autoTime = 0;
    _autoSetpoint = _autoTable[_autoCount].fSp;
    _autoTarget = _autoTable[0].iSp;
    _autoPeriod = _autoTable[0].holdT;
};

void autoDevice::autoInitialize(float initSP, bool verbose)
{
    _autoCount = 0;
    _autoStartTimeMillis = millis();
    _autoTime = 0;
    _autoRamp = _autoTable[0].rampT;
    _autoHold = _autoTable[0].holdT;
    _autoPeriod = _autoHold + _autoRamp;
    _autoSetpoint = initSP;
    _autoTarget = _autoTable[0].iSp;
    _autoSlope = (_autoTarget - _autoSetpoint) / ((_autoRamp != 0) ? _autoRamp : 1);
    _inAuto = true;
};

// *Adjust autoStart time based on synch request aligned to beacon which is integer multiple of SECONDS
void autoDevice::synchAutoTime(int count) {
    /*
    unsigned long tmp = millis() - _autoStartTimeMillis;
    int remainder = tmp%binSECONDS;
    unsigned long tmp2 = _autoStartTimeMillis;
    _autoStartTimeMillis = _autoStartTimeMillis - remainder + ((remainder > binSECONDS/2) ? (binSECONDS) : 0);  
    Serial.printf("SYNCH ... millisRun=%d, remainder = %d, startTime =%d nstartime = %d\n",tmp, remainder, tmp2, _autoStartTimeMillis);
    */
    _autoStartTimeMillis = millis();
    _autoCount = count;
    _autoIsChanged = true;
    if (_autoTable[_autoCount].fSp >= 0) _autoSetpoint = _autoTable[_autoCount].fSp;
};

int autoDevice::autoLoopSimple(uint8_t simpleAutoSteps, bool verbose)
{
    _autoTime =  (millis() - _autoStartTimeMillis) / binSECONDS;
    if (verbose) Serial.printf("In Simple Auto Step=%d, start = %lu, millis = %lu, time=%lu, Period=%lu, fSp=%f\n", 
                                _autoCount, _autoStartTimeMillis/binSECONDS, millis()/binSECONDS, _autoTime, _autoPeriod, _autoTable[_autoCount].fSp);
    if (_autoTime > _autoPeriod)
    {
        _autoStartTimeMillis = millis();
        _autoTime = 0;
        _autoCount += 1;
        _autoIsChanged = true;
        if (_autoTable[_autoCount].fSp >= 0) _autoSetpoint = _autoTable[_autoCount].fSp;
        else if (_autoCount > simpleAutoSteps || _autoCount < 1 || _autoTable[_autoCount].iSp < 0)
        {
            _autoCount = 1;
            if (_autoTable[_autoCount].fSp >= 0) _autoSetpoint = _autoTable[_autoCount].fSp;
            else return (AUTOSTATUS_ERROR);
            _autoIsChanged = true;
        }
    }
    else
    {
        _autoTime += 1;
        _autoIsChanged = false;
    }

    return (AUTOSTATUS_RUNNING);
};

int autoDevice::autoLoop(bool verbose)
{
    if (verbose) { Serial.println("In Auto Loop"); }

    _autoTime =  (millis() - _autoStartTimeMillis) / binSECONDS;
    _autoIsChanged = false;
    if (_autoCount < 0) {
        if (verbose) { Serial.printf("Illegal negative autoCount=%d\n", _autoCount); }
        _autoCount = 0;
        _inAuto = false;
        return (AUTOSTATUS_ERROR);
    }
    else if (_autoCount > NUM_AUTO_STEPS) {
        if (verbose) { Serial.printf("Auto Ending with max number of steps=%d\n", _autoCount); }
        _autoCount = 0;
        _inAuto = false;
        return (AUTOSTATUS_OUTOFSTEPS);
    }
    else if (_autoTime >= _autoPeriod) {
        if (_autoTable[_autoCount + 1].iSp == -99)
        {
            autoInitialize(_autoSetpoint, verbose);
            if (verbose) { Serial.printf("Auto restarting Cycle next SP = %f\n", _autoSetpoint); }
            _inAuto = true;
            return (AUTOSTATUS_RUNNING);
        }
        else if (_autoTable[_autoCount + 1].iSp < 0) {
            _autoCount = 0;
            if (verbose) { Serial.printf("Auto Ending with negative Setpoint=%f\n", _autoSetpoint); }
            _inAuto = false;
            return (AUTOSTATUS_LAST);
        }
        else
        {
            _autoStartTimeMillis = millis();
            _autoTime = 0;
            _autoCount++;
            _autoRamp = _autoTable[_autoCount].rampT;
            _autoHold = _autoTable[_autoCount].holdT;
            _autoPeriod = _autoRamp + _autoHold;
            _autoTarget = _autoTable[_autoCount].iSp;
            _autoSlope = (_autoTarget - _autoSetpoint) / ((_autoRamp != 0) ? _autoRamp : 1);
            if (verbose) {
                Serial.printf("Transition to next Auto Step=%d, time=%lu, Period=%lu, fSp=%f, target=%d, slope=%f\n",
                              _autoCount, _autoTime, _autoPeriod, _autoSetpoint, _autoTarget, _autoSlope);
            }
            _inAuto = true;
            return (AUTOSTATUS_RUNNING);
        }
    }
    else {
//        _autoTime++;
        if (_autoTime < _autoRamp)
        {
            if (_autoSlope > 0) { _autoSetpoint = min(_autoSetpoint + _autoSlope, (float)_autoTarget); }
            else if (_autoSlope < 0) { _autoSetpoint = max(_autoSetpoint + _autoSlope, (float)_autoTarget); }
            else { _autoSetpoint = _autoTable[_autoCount].fSp; }
        }
        if (_autoTime >= _autoRamp) { _autoSetpoint = _autoTarget; }
        _lastSP = _SP;
        _SP = static_cast<int>(_autoSetpoint);
        if (_lastSP != _SP) { _autoIsChanged = true; }
        if (verbose) { Serial.printf("Running setpoint=%f, count=%d, time=%lu\n", _autoSetpoint, _autoCount, _autoTime); }
        _inAuto = true;
        return (AUTOSTATUS_RUNNING);
    }
};
