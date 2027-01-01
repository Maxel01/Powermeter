#pragma once
#include <Arduino.h>

class IImuSensor {
public:
    virtual ~IImuSensor() {}

    // Initializes the IMU hardware
    virtual bool begin() = 0;

    // ax, ay in g; gz in deg/s (positive = forward crank rotation).
    virtual bool readCrankMotion(float& ax, float& ay, float& gz) = 0;

    // Power / Mode management
    virtual void enableMeasurement() = 0;
    virtual void disableMeasurement() = 0;

    // Wake on motion interrupt configuration
    virtual void enableWakeOnMotion() = 0;
    virtual void disableWakeOnMotion() = 0;
    virtual void clearWakeInterrupt() {}
};
