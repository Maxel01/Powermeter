#pragma once
#include <Arduino_BMI270_BMM150.h>

class ImuSensor : public BoschSensorClass {
public:
    ImuSensor(TwoWire& wire = Wire);
    int begin(CfgBoshSensor_t cfg = BOSCH_ACCELEROMETER_ONLY);
    virtual int readGyroscope(float& x, float& y, float& z); // Results are in degrees/second.
    struct bmi2_dev* dev;

protected:
    virtual int8_t configure_sensor(struct bmi2_dev *dev) override;
};

extern ImuSensor imuSensor;

#undef IMU
#define IMU imuSensor