#pragma once
#include <Arduino.h>
#include "../../hal/imu_interface.h"

#if defined(ARDUINO_ARDUINO_NANO33BLE) || defined(TARGET_ARDUINO_NANO33BLE) || defined(BOARD_NANO_33_BLE)

#include <Arduino_BMI270_BMM150.h>

class ImuBmi270 : public IImuSensor, private BoschSensorClass {
public:
    explicit ImuBmi270(TwoWire& wire = Wire1);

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

protected:
    int8_t configure_sensor(struct bmi2_dev* dev) override;

private:
    enum BmiMode {
        MODE_MEASUREMENT,
        MODE_WAKE_MOTION
    };

    BmiMode currentMode;
    struct bmi2_dev* bmiDev;
    void (*motionCallback)();
};

#endif
