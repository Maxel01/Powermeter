#pragma once
#include <Arduino_BMI270_BMM150.h>
#include "state_management.h"

enum imu_type {
    IMU_WAKE_SYSTEM,
    IMU_MEASUREMENT
};

class ImuSensor : public BoschSensorClass {
public:
    ImuSensor(enum imu_type type, TwoWire& wire = Wire);
    int begin(CfgBoshSensor_t cfg = BOSCH_ACCELEROMETER_ONLY);
    virtual int readGyroscope(float& x, float& y, float& z); // Results are in degrees/second.
    struct bmi2_dev* dev;

protected:
    virtual int8_t configure_sensor(struct bmi2_dev *dev) override;

private:
    enum imu_type type;
};

void enableImuMeasurementSensor();
void disableImuMeasurementSensor();

void enableAccelAnyMotion();
void disableAccelAnyMotion();

extern ImuSensor imuMeasurementSensor;
#ifndef TARGET_ARDUINO_NANO33BLE
extern ImuSensor imuWakeSystemSensor;
#endif