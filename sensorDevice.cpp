/* ************************************************************************************
 * sensorDevice.cpp
 ************************************************************************************
 *  Reel Sensor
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
#include <sensorDevice.hpp>

//* autoDevice Class. Base class for building sequential controller

movingAverage::movingAverage(uint8_t averages) {
    _numAverages = averages ? averages : 1;
    _bufIndex = 0;
    _initialized = false;
};

bool movingAverage::compute(float input) {
    float fTmp = input/_numAverages;
    if ( !_initialized ) {
        _output=input;
        for (int i =0; i < _numAverages; i++) {
            _aveBuffer[i]=fTmp;
            _initialized=true;
        }
        return(false);
    }
    else {
        _output += fTmp;
        _output += -_aveBuffer[_bufIndex];
        _aveBuffer[_bufIndex]=fTmp;
        _bufIndex = static_cast<uint8_t>((_bufIndex + 1) % _numAverages);
        return(true);
    }
};

sensorDevice::sensorDevice(float max, float min, uint8_t id) {
    putSensorValue(0.0);
    putLastSensorValue(0.0);
    putSensorMin(min);
    putSensorMax(max);
    putSensorID(id);
};

bool sensorDevice::getRightHand() { return (_rightHand);}
void sensorDevice::putRightHand(bool flag) {_rightHand = flag;}

uint8_t sensorDevice::getSensorID() { return (_id);}
void sensorDevice::putSensorID(uint8_t id) {_id = id;}

sensorValue_t sensorDevice::getSensorValueT() { return (_sensorValue);}
float sensorDevice::getSensorValue() { return (_sensorValue.value);}
void sensorDevice::putSensorValue(float value) { _sensorValue.value=value;}

float sensorDevice::getLastSensorValue() { return (_lastValue);}
void sensorDevice::putLastSensorValue(float value) { _lastValue=value;}

float sensorDevice::getSensorMax() { return (_maxValue);}
void sensorDevice::putSensorMax(float value) { _maxValue=value;}

float sensorDevice::getSensorMin() { return (_minValue);}
void sensorDevice::putSensorMin(float value) { _minValue=value;}

smartTachometer::smartTachometer(uint8_t pin, uint8_t averages, float min, float max, uint8_t id) : sensorDevice(min, max, id) {
    if (averages > MAX_AVERAGES || averages < 0) {
        _averageBufferP= new movingAverage(MAX_AVERAGES);
    }
    _tachInP = new inputButton(pin);
    _tachInP->Init(TACH_IN_LOW);
};

float smartTachometer::readSensor() {
    _tachInP->readButton();
    if (_tachInP->actionUP()) {
        _lastTime = _time;
        _time = millis();
        _rpm= 1/(MINUTE_PER_MILLISECOND*(_time - _lastTime));
        putSensorValue(_rpm);
        return(_rpm);
    }
    return getSensorValue();
};

smartDownriggerReel::smartDownriggerReel(uint8_t pin1, uint8_t pin2, float min, float max, uint8_t id): sensorDevice(min, max, id){
    _pin1=pin1; _pin2=pin2;
    averageBufferP = new movingAverage(4);
    reelSensorP = new quadratureDevice(_pin1, _pin2);
    reelSensorP->init();
};

void smartDownriggerReel::sensorAdd(int value){
    newSensor += value;
    long diff = (newSensor - oldSensor);
    if (diff !=0) {
        _lastDepth=_depth;
        for (int i=0; i<abs(diff); i++) {
            if (diff > 0) { _depth += (getRightHand() ? +1 : -1);}
            else if (diff < 0) { _depth += (getRightHand() ? -1 : +1);}
        }
        putLastSensorValue(getSensorValue());
        putSensorValue(_depth*SENSOR_SCALED_TO_FEET);
        oldSensor = newSensor;
    }
};

bool smartDownriggerReel::sensorRead(){
    bool flag;
    newSensor += reelSensorP->readQuadrature();
    long diff = (newSensor - oldSensor);
    if (diff !=0) {
        _lastDepth=_depth;
        flag = true;
        for (int i=0; i<abs(diff); i++) {
            if (diff > 0) { _depth += (getRightHand() ? +1 : -1);}
            else if (diff < 0) { _depth += (getRightHand() ? -1 : +1);}
        }
        putLastSensorValue(getSensorValue());
        putSensorValue(_depth*SENSOR_SCALED_TO_FEET);
        oldSensor = newSensor;
    }
    else {flag = false; }
    return(flag);
};

uint8_t smartDownriggerReel::getQuadState(){ return(reelSensorP->getState()); }

sensorValue_t smartDownriggerReel::sensorGet(){ return(getSensorValueT()); };