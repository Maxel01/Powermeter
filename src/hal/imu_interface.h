#pragma once
#include <Arduino.h>

class IImuSensor {
public:
    virtual ~IImuSensor() {}

    // Initializes the IMU hardware
    virtual bool begin() = 0;

    // Measurement data access
    virtual int accelerationAvailable() = 0;
    virtual int readAcceleration(float& x, float& y, float& z) = 0;

    virtual int gyroscopeAvailable() = 0;
    virtual int readGyroscope(float& x, float& y, float& z) = 0;

    // Power / Mode management
    virtual void enableMeasurement() = 0;
    virtual void disableMeasurement() = 0;

    // Wake on motion interrupt configuration
    virtual void enableWakeOnMotion() = 0;
    virtual void disableWakeOnMotion() = 0;
    virtual void clearWakeInterrupt() {}
};
