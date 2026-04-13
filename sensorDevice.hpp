/* ************************************************************************************
 * sensorDevice.h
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
#pragma once

#include <Arduino.h>
#include <PKG_timers.hpp>
#include <PKG_inputs.hpp>

//* autoDevice Class. Base class for building sequential controller
#define NUM_AUTO_STEPS   20
#ifndef SECONDS
    #define SECONDS 1000
#endif

constexpr int8_t MAX_AVERAGES=16;

typedef enum { SENSOR1, SENSOR2, SENSOR3,SENSOR4, SENSORIDMAX} sensorID_t;

struct sensorValue_t {
    uint8_t id;
    uint8_t dest;
    float value;
};

typedef enum { sensorDOWN, sensorUP, sensorNONE, sensorMAX } SENSOR_t;

class movingAverage {
private:
    bool _initialized {false};
    float _aveBuffer[MAX_AVERAGES];
    float _output {0.0f};
    uint8_t _numAverages {0};
    uint8_t _bufIndex {0};

public:
    movingAverage(uint8_t);
    bool  init(bool=true);
    bool  compute(float);

};

class sensorDevice {
protected:
    bool _rightHand {true};

    float _lastValue;
    float _maxValue;
    float _minValue;

    sensorValue_t   _sensorValue;

    uint8_t _id;

public:
    sensorDevice(float, float, uint8_t) ;
    ~sensorDevice() {;}

    uint8_t getSensorID();
    void putSensorID(uint8_t);

    sensorValue_t  getSensorValueT();
    float getSensorValue();
    void putSensorValue(float);

    bool getRightHand();
    void putRightHand(bool);

    float getLastSensorValue();
    void putLastSensorValue(float);

    float getSensorMax();
    void putSensorMax(float);

    float getSensorMin();
    void putSensorMin(float);
};

class smartTachometer : public sensorDevice {

protected:
    uint8_t _inputPin;
    float _rpm;

    long int _time, _lastTime;

    inputButton* _tachInP {nullptr};
    movingAverage* _averageBufferP {nullptr};

public:
    smartTachometer(uint8_t, uint8_t, float, float, uint8_t);
//    bool  init(uint8_t, uint8_t);
    float  readSensor();
};

constexpr float MINUTE_PER_MILLISECOND=0.0000166667;
constexpr bool TACH_IN_LOW=false;
constexpr float SENSOR_SCALED_TO_FEET=0.102361;

class smartDownriggerReel : public sensorDevice {
protected:
    uint8_t _pin1,_pin2 ;
    float _depth {0.0};
    float _lastDepth {0.0};   
    long newSensor, oldSensor;
    
    inputButton* input1;
    inputButton* input2;

    quadratureDevice* reelSensorP;
    movingAverage* averageBufferP;

public:
    smartDownriggerReel(uint8_t, uint8_t, float, float, uint8_t);
//    bool  init(uint8_t, uint8_t);
    bool  sensorRead();
    sensorValue_t sensorGet();
    void sensorAdd(int);
    uint8_t getQuadState();
};