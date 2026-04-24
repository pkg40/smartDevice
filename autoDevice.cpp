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
#include <logger.hpp>

//class myTimer _tickTimer(SECONDS);

//// Helper method implementation
//template <typename T>
//bool autoDevice<T>::isValidIndex(int index) const {
//    return (index >= 0 && index < NUM_AUTO_STEPS);
//}

template <typename T>
void autoDevice<T>::putAutoSetPoint(T value)
{
    _autoSetpoint = _autoTable[0].setPt = value;
};

template <typename T>
void autoDevice<T>::putAutoSetPoint(T value, int index)
{
    int safe_index = safeIndex(index);
    _autoTable[safe_index].setPt = value;
    if (safe_index == _autoCount) _autoSetpoint = value;
};

template <typename T>
int autoDevice<T>::getRepeatCount() { return (_repeatCount); };

template <typename T>
void autoDevice<T>::putRepeatCount(int value) { _repeatCount = value; };

template <typename T>
T autoDevice<T>::getAutoSetPoint()
{
    return static_cast<T>(_autoSetpoint);
};

template <typename T>
T autoDevice<T>::getAutoSetPoint(int index)
{
    int safe_index = safeIndex(index);
    return _autoTable[safe_index].setPt;
};

template <typename T>
void autoDevice<T>::putAutoRamp(int value) { _autoRamp = _autoTable[0].rampT = value; };

template <typename T>
void autoDevice<T>::putAutoRamp(int value, int index) { 
    int safe_index = safeIndex(index);
    _autoRamp = _autoTable[safe_index].rampT = value; 
};

template <typename T>
int autoDevice<T>::getAutoRamp() { return (_autoRamp); };

template <typename T>
int autoDevice<T>::getAutoRamp(int index) { 
    return (_autoTable[safeIndex(index)].rampT); 
};

template <typename T>
void autoDevice<T>::putAutoHold(int value, int index) { 
    int safe_index = safeIndex(index);
    _autoHold = _autoTable[safe_index].holdT = value; 
};

template <typename T>
void autoDevice<T>::putAutoHold(int value) { _autoHold = _autoTable[0].holdT = value; };

template <typename T>
int autoDevice<T>::getAutoHold(int index) { 
    return (_autoTable[safeIndex(index)].holdT); 
};

template <typename T>
int autoDevice<T>::getAutoHold() { return (_autoHold); };

template <typename T>
void autoDevice<T>::putAutoPeriod(int period) { (_autoPeriod = period); };

template <typename T>
int autoDevice<T>::getAutoPeriod() { return (_autoPeriod); };

template <typename T>
void autoDevice<T>::putAutoSteps(int steps) {
    int safe_steps = steps;
    if (safe_steps < 1) {
        LOG_WARN(LOG_CAT_MOTOR,
                 "putAutoSteps: invalid value %d, clamping to 1",
                 steps);
        safe_steps = 1;
    } else if (safe_steps > NUM_AUTO_STEPS) {
        LOG_WARN(LOG_CAT_MOTOR,
                 "putAutoSteps: value %d exceeds max %d, clamping",
                 steps,
                 NUM_AUTO_STEPS);
        safe_steps = NUM_AUTO_STEPS;
    }
    _autoSteps = safe_steps;
};

template <typename T>
void autoDevice<T>::putAutoRepeats(int repeats) {
    int safe_repeats = repeats;
    if (safe_repeats < DEF_AUTOREPEATS) {
        LOG_WARN(LOG_CAT_MOTOR,
                 "putAutoRepeats: invalid value %d, clamping to %d",
                 repeats,
                 DEF_AUTOREPEATS);
        safe_repeats = DEF_AUTOREPEATS;
    } else if (safe_repeats > MAX_AUTOREPEATS) {
        LOG_WARN(LOG_CAT_MOTOR,
                 "putAutoRepeats: value %d exceeds max %d, clamping",
                 repeats,
                 MAX_AUTOREPEATS);
        safe_repeats = MAX_AUTOREPEATS;
    }
    _autoRepeats = safe_repeats;
};

template <typename T>
int autoDevice<T>::getAutoRepeats() { return (_autoRepeats); };

template <typename T>
int autoDevice<T>::getAutoSteps() { return (_autoSteps); };

template <typename T>
void autoDevice<T>::putAutoType(int value) { _autoType = value; };

template <typename T>
int autoDevice<T>::getAutoType() { return (_autoType); };

template <typename T>
void autoDevice<T>::putAutoCount(int value) { _autoCount = value; };

template <typename T>
int autoDevice<T>::getAutoCount() { return (_autoCount); };

template <typename T>
void autoDevice<T>::putAutoTime(unsigned long value) { _autoTime = value; };

template <typename T>
unsigned long autoDevice<T>::getAutoTime() { return (_autoTime); };

template <typename T>
unsigned long autoDevice<T>::getAutoElapsedBins() const {
	if (!_inAuto) {
		return 0;
	}
	return (millis() - _autoStartTimeMillis) / binSECONDS;
}

template <typename T>
void autoDevice<T>::putAutoTimeMillis(unsigned long value) { _autoTimeMillis = value; };

template <typename T>
unsigned long autoDevice<T>::getAutoTimeMillis() { return (_autoTimeMillis); };

template <typename T>
void autoDevice<T>::putAutoStartTime(unsigned long value) { _autoStartTime = value; };

template <typename T>
unsigned long autoDevice<T>::getAutoStartTime() { return (_autoStartTime); };

template <typename T>
void autoDevice<T>::putAutoStartTimeMillis(unsigned long value) { _autoStartTimeMillis = value; };

template <typename T>
unsigned long autoDevice<T>::getAutoStartTimeMillis() { return (_autoStartTimeMillis); };

template <typename T>
void autoDevice<T>::putAutoIsChanged(bool flag) { _autoIsChanged = flag; };

template <typename T>
bool autoDevice<T>::getAutoIsChanged() { return (_autoIsChanged); };

template <typename T>
bool autoDevice<T>::inAuto() { return (_inAuto); };

template <typename T>
void autoDevice<T>::stopAuto() {
    _inAuto = false;
    _autoCount = 0;
};

template <typename T>
void autoDevice<T>::autoInitializeSimple(bool verbose)
{
    _autoCount = 0;  // Start at step 0, not step 1
    _autoStartTimeMillis = millis();
    _autoTime = 0;
    
    // Safe array access with clamping
    int safe_index = safeIndex(_autoCount);
    _autoSetpoint = _autoTable[safe_index].setPt;
    _autoTarget = static_cast<int>(_autoTable[safe_index].setPt);
    _autoPeriod = _autoTable[safe_index].holdT; // Use current step's hold time

    _repeatCount = 0;
    
    _inAuto = true; // Set auto mode flag
    _autoIsChanged = true; // Force initial setpoint application
    _SP = static_cast<int>(_autoSetpoint);
    _lastSP = _SP;
    
    LOG_INFO(LOG_CAT_MOTOR,
             "autoInitializeSimple: count=%d setpoint=%d period=%lu repeats=%d configuredSteps=%d",
             _autoCount,
             static_cast<int>(_autoSetpoint),
             _autoPeriod,
             _autoRepeats,
             _autoSteps);
    if (verbose) {
        LOG_DEBUG(LOG_CAT_MOTOR,
                  "autoInitializeSimple (verbose): hold=%d ramp=%d startMillis=%lu",
                  _autoTable[safeIndex(_autoCount)].holdT,
                  _autoTable[safeIndex(_autoCount)].rampT,
                  _autoStartTimeMillis);
    }
};

template <typename T>
void autoDevice<T>::autoInitialize(float initSP, bool verbose)
{
    _autoCount = 0;
    _autoStartTimeMillis = millis();
    _autoTime = 0;
    _autoRamp = _autoTable[0].rampT;
    _autoHold = _autoTable[0].holdT;
    _autoPeriod = _autoHold + _autoRamp;
    _autoSetpoint = initSP;
    _autoTarget = static_cast<int>(_autoTable[0].setPt);
    _autoSlope = (_autoTarget - _autoSetpoint) / ((_autoRamp != 0) ? _autoRamp : 1);
    _inAuto = true;

    LOG_INFO(LOG_CAT_MOTOR,
             "autoInitialize: count=%d initSP=%f target=%d ramp=%d hold=%d period=%lu",
             _autoCount,
             static_cast<double>(_autoSetpoint),
             _autoTarget,
             _autoRamp,
             _autoHold,
             _autoPeriod);
    if (verbose) {
        LOG_DEBUG(LOG_CAT_MOTOR,
                  "autoInitialize (verbose): slope=%f startMillis=%lu",
                  static_cast<double>(_autoSlope),
                  _autoStartTimeMillis);
    }
};

// *Adjust autoStart time based on synch request aligned to beacon which is integer multiple of SECONDS
template <typename T>
void autoDevice<T>::synchAutoTime(int count) {
    /*
    unsigned long tmp = millis() - _autoStartTimeMillis;
    int remainder = tmp%binSECONDS;
    unsigned long tmp2 = _autoStartTimeMillis;
    _autoStartTimeMillis = _autoStartTimeMillis - remainder + ((remainder > binSECONDS/2) ? (binSECONDS) : 0);  
    LOG_DEBUG(LOG_CAT_MOTOR, "SYNCH ... millisRun=%d, remainder = %d, startTime =%d nstartime = %d", tmp, remainder, tmp2, _autoStartTimeMillis);
    */
    _autoStartTimeMillis = millis();
    
    // Use safe clamping for count parameter
    _autoCount = safeIndex(count);
    
    _autoIsChanged = true;
    
    // Safe array access with clamped index  
    int safe_index = safeIndex(_autoCount);
    if (_autoTable[safe_index].setPt >= 0) {
        _autoSetpoint = _autoTable[safe_index].setPt;
    }

    LOG_DEBUG(LOG_CAT_MOTOR,
              "synchAutoTime: requested=%d clamped=%d setpoint=%f startMillis=%lu",
              count,
              _autoCount,
              static_cast<double>(_autoSetpoint),
              _autoStartTimeMillis);
};

template <typename T>
int autoDevice<T>::autoLoopSimple(uint8_t simpleAutoSteps, bool verbose)
{
    int configuredSteps = _autoSteps;
    if (configuredSteps < 1) {
        configuredSteps = 1;
    } else if (configuredSteps > NUM_AUTO_STEPS) {
        configuredSteps = NUM_AUTO_STEPS;
    }

    int stepLimit = configuredSteps;
    if (simpleAutoSteps == 0) {
        if (!_zeroStepWarningIssued) {
            LOG_WARN(LOG_CAT_MOTOR,
                     "autoLoopSimple: requested 0 steps, using configured=%d",
                     configuredSteps);
            _zeroStepWarningIssued = true;
        }
        stepLimit = configuredSteps;
    } else if (simpleAutoSteps > configuredSteps) {
        LOG_INFO(LOG_CAT_MOTOR,
                 "autoLoopSimple: requested steps=%d exceeds configured=%d, clamping",
                 simpleAutoSteps,
                 configuredSteps);
        stepLimit = configuredSteps;
        _zeroStepWarningIssued = false;
    } else if (simpleAutoSteps > 0 && simpleAutoSteps < configuredSteps) {
        stepLimit = simpleAutoSteps;
        _zeroStepWarningIssued = false;
    } else {
        _zeroStepWarningIssued = false;
    }

    if (_repeatCount >= _autoRepeats) {
        _inAuto = false;
        LOG_INFO(LOG_CAT_MOTOR,
                 "autoLoopSimple: repeats complete repeatCount=%d maxRepeats=%d",
                 _repeatCount,
                 _autoRepeats);
        return (AUTOSTATUS_LAST);
    }

    _autoTime =  (millis() - _autoStartTimeMillis) / binSECONDS;
    LOG_DEBUG(LOG_CAT_MOTOR,
              "autoLoopSimple: count=%d time=%lu/%lu setpoint=%f repeat=%d/%d",
              _autoCount,
              _autoTime,
              _autoPeriod,
              static_cast<double>(_autoSetpoint),
              _repeatCount,
              _autoRepeats);

    if (_autoTime > _autoPeriod)
    {
        _autoStartTimeMillis = millis();
        _autoTime = 0;
        _autoCount += 1;
        _autoIsChanged = true;
        
        // If step count exceeded OR current step setpoint is invalid, reset to step 1
        int safe_index = safeIndex(_autoCount);
        if (_autoCount >= stepLimit || _autoTable[safe_index].setPt < 0)
        {
            _autoCount = 0;
            safe_index = safeIndex(_autoCount);
            if (_autoTable[safe_index].setPt >= 0) {
                int restartHold = _autoTable[safe_index].holdT;
                if (restartHold <= 0) {
                    restartHold = static_cast<int>(_autoPeriod);
                }
                LOG_INFO(LOG_CAT_MOTOR,
                         "autoLoopSimple: cycle restart nextStep=%d setpoint=%d hold=%d",
                         _autoCount + 1,
                         static_cast<int>(_autoTable[safe_index].setPt),
                         restartHold);
                _autoSetpoint = _autoTable[safe_index].setPt;
                _autoPeriod = _autoTable[safe_index].holdT; // Update period for reset step
                if (_autoPeriod <= 0) {
                    _autoPeriod = restartHold;
                    _autoTable[safe_index].holdT = restartHold;
                }
                _repeatCount++;
                LOG_INFO(LOG_CAT_MOTOR,
                         "autoLoopSimple: repeat progress %d/%d",
                         _repeatCount,
                         _autoRepeats);
                if (_repeatCount >= _autoRepeats && _autoRepeats > 0) {
                    LOG_INFO(LOG_CAT_MOTOR,
                             "autoLoopSimple: repeat limit reached, next loop will exit");
                }
                LOG_DEBUG(LOG_CAT_MOTOR,
                          "autoLoopSimple: repeat incremented repeatCount=%d",
                          _repeatCount);
            }
            else {
                _autoIsChanged = true;
                _autoSetpoint = 0;
                _inAuto = false;
                LOG_WARN(LOG_CAT_MOTOR,
                         "autoLoopSimple: invalid restart step detected, terminating");
                return (AUTOSTATUS_OUTOFSTEPS);
            }
        }
        else {
            int holdValue = _autoTable[safe_index].holdT;
            if (holdValue <= 0) {
                holdValue = static_cast<int>(_autoPeriod);
            }
            LOG_INFO(LOG_CAT_MOTOR,
                     "autoLoopSimple: advance to step=%d/%d setpoint=%d hold=%d",
                     _autoCount + 1,
                     stepLimit,
                     static_cast<int>(_autoTable[safe_index].setPt),
                     holdValue);
            _autoSetpoint = _autoTable[safe_index].setPt;
            _autoPeriod = _autoTable[safe_index].holdT;
            if (_autoPeriod <= 0) {
                _autoPeriod = holdValue;
                _autoTable[safe_index].holdT = holdValue;
            }
        }
    }
    else
    {
        // Don't clear _autoIsChanged here — let the caller consume it.
        // Clearing unconditionally wiped the initial flag set by autoInitializeSimple()
        // before the auto tick could read it.
    }

    return (AUTOSTATUS_RUNNING);
};

template <typename T>
int autoDevice<T>::autoLoop(bool verbose)
{
    if (verbose) { LOG_DEBUG(LOG_CAT_MOTOR, "autoLoop: enter verbose"); }

    _autoTime =  (millis() - _autoStartTimeMillis) / binSECONDS;
    _autoIsChanged = false;
    if (_autoCount < 0) {
        LOG_ERROR(LOG_CAT_MOTOR, "autoLoop: negative autoCount=%d", _autoCount);
        _autoCount = 0;
        _inAuto = false;
        return (AUTOSTATUS_ERROR);
    }
    else if (_autoCount > NUM_AUTO_STEPS) {
        LOG_WARN(LOG_CAT_MOTOR, "autoLoop: autoCount exceeded max steps=%d", _autoCount);
        _autoCount = 0;
        _inAuto = false;
        return (AUTOSTATUS_OUTOFSTEPS);
    }
    else if (_autoTime >= _autoPeriod) {
        // Check bounds for next step access using clamping
        int nextStep = _autoCount + 1;
        int safe_next_index = safeIndex(nextStep);
        
        // If we had to clamp, it means we exceeded bounds - end sequence
        if (nextStep != safe_next_index) {
            _autoCount = 0;
            LOG_WARN(LOG_CAT_MOTOR, "autoLoop: next step %d out of bounds", nextStep);
            _inAuto = false;
            return (AUTOSTATUS_OUTOFSTEPS);
        }
        
        if (_autoTable[safe_next_index].setPt == -99)
        {
            autoInitialize(_autoSetpoint, verbose);
            LOG_INFO(LOG_CAT_MOTOR,
                     "autoLoop: sentinel detected, restarting cycle at setpoint=%f",
                     static_cast<double>(_autoSetpoint));
            _inAuto = true;
            return (AUTOSTATUS_RUNNING);
        }
        else if (_autoTable[safe_next_index].setPt < 0) {
            _autoCount = 0;
            LOG_INFO(LOG_CAT_MOTOR,
                     "autoLoop: terminating on negative setpoint current=%f nextIndex=%d",
                     static_cast<double>(_autoSetpoint),
                     safe_next_index);
            _inAuto = false;
            return (AUTOSTATUS_LAST);
        }
        else
        {
            _autoStartTimeMillis = millis();
            _autoTime = 0;
            _autoCount++;
            
            // Safe access to current step after increment using clamping
            int safe_current_index = safeIndex(_autoCount);
            _autoRamp = _autoTable[safe_current_index].rampT;
            _autoHold = _autoTable[safe_current_index].holdT;
            _autoPeriod = _autoRamp + _autoHold;
            _autoTarget = static_cast<int>(_autoTable[safe_current_index].setPt);
            _autoSlope = (_autoTarget - _autoSetpoint) / ((_autoRamp != 0) ? _autoRamp : 1);
            LOG_INFO(LOG_CAT_MOTOR,
                     "autoLoop: step transition step=%d target=%d ramp=%d hold=%d period=%lu slope=%f",
                     _autoCount,
                     _autoTarget,
                     _autoRamp,
                     _autoHold,
                     _autoPeriod,
                     static_cast<double>(_autoSlope));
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
            else { 
                // Safe array access using clamping
                int safe_current_index = safeIndex(_autoCount);
                _autoSetpoint = _autoTable[safe_current_index].setPt; 
            }
        }
        if (_autoTime >= _autoRamp) { _autoSetpoint = _autoTarget; }
        _lastSP = _SP;
        _SP = static_cast<int>(_autoSetpoint);
        if (_lastSP != _SP) { _autoIsChanged = true; }
        LOG_DEBUG(LOG_CAT_MOTOR,
                  "autoLoop: running step=%d setpoint=%f target=%d ramp=%d hold=%d elapsed=%lu/%lu",
                  _autoCount,
                  static_cast<double>(_autoSetpoint),
                  _autoTarget,
                  _autoRamp,
                  _autoHold,
                  _autoTime,
                  _autoPeriod);
        _inAuto = true;
        return (AUTOSTATUS_RUNNING);
    }
};

template class autoDevice<int>;
template class autoDevice<float>;
