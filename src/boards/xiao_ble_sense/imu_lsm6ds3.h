#pragma once
#include <Arduino.h>
#include "../../hal/imu_interface.h"
#include "../../hal/board_config.h"

#if defined(BOARD_XIAO_BLE_SENSE)
#include <LSM6DS3.h>

class ImuLsm6ds3 : public IImuSensor {
public:
    explicit ImuLsm6ds3(uint8_t address = 0x6A);

    // IImuSensor implementation
    bool begin() override;
    int accelerationAvailable() override;
    int readAcceleration(float& x, float& y, float& z) override;
    int gyroscopeAvailable() override;
    int readGyroscope(float& x, float& y, float& z) override;
    void enableMeasurement() override;
    void disableMeasurement() override;
    void enableWakeOnMotion(void (*onMotionCallback)()) override;
    void disableWakeOnMotion() override;

private:
    LSM6DS3 lsm;
    void (*motionCallback)();
    int interruptPin;
    bool interruptAttached;
};

#endif
