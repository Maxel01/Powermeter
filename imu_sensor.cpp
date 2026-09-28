#include "imu_sensor.h"

#define GYRO_RANGE (BMI2_GYR_RANGE_2000)
#define GYRO_SCALE (1 << GYRO_RANGE)

void imuInterrupt() {
    uint16_t status = 0;
    int8_t rslt = bmi2_get_int_status(&status, imuWakeSystemSensor.dev);

    Serial.print("IMU Interrupt triggered, status: 0x");
    Serial.println(status, HEX);

    if (state == PMState::Idle && (status & BMI2_ANY_MOT_INT_MASK)) {
        Serial.println("Any motion detected - waking up!");
        wakeRequested = true;
    } else {
        Serial.println("Interrupt but not in idle state or not any motion");
    }
}

ImuSensor::ImuSensor(enum imu_type type, TwoWire& wire) : BoschSensorClass(wire) {
    this->type = type;
}

int ImuSensor::begin(CfgBoshSensor_t cfg) {
    Serial.println("Begin Sensor: ");
    int retVal = BoschSensorClass::begin(cfg);
    Serial.println(retVal);
    Serial.print("Acceleration Sample Rate: ");
    Serial.println(this->accelerationSampleRate());
    return retVal;
}

int ImuSensor::readGyroscope(float& x, float& y, float& z) {
    int retVal = BoschSensorClass::readGyroscope(x, y, z);
    x /= GYRO_SCALE;
    y /= GYRO_SCALE;
    z /= GYRO_SCALE;
    return retVal;
}

int8_t ImuSensor::configure_sensor(struct bmi2_dev *dev) {
    this->dev = dev;
    int8_t rslt;

    struct bmi2_int_pin_config int_pin_cfg;
    int_pin_cfg.pin_type = BMI2_INT1;
    int_pin_cfg.int_latch = BMI2_INT_NON_LATCH;
    int_pin_cfg.pin_cfg[0].lvl = BMI2_INT_ACTIVE_HIGH;
    int_pin_cfg.pin_cfg[0].od = BMI2_INT_PUSH_PULL;
    int_pin_cfg.pin_cfg[0].output_en = BMI2_INT_OUTPUT_ENABLE;
    int_pin_cfg.pin_cfg[0].input_en = BMI2_INT_INPUT_DISABLE;

    if (type == IMU_WAKE_SYSTEM) {
        uint8_t sens_list[2] = { BMI2_ACCEL, BMI2_ANY_MOTION };

        struct bmi2_sens_config sens_cfg[2];
        sens_cfg[0].type = BMI2_ACCEL;
        sens_cfg[0].cfg.acc.bwp = BMI2_ACC_OSR2_AVG2;
        sens_cfg[0].cfg.acc.odr = BMI2_ACC_ODR_100HZ;
        sens_cfg[0].cfg.acc.filter_perf = BMI2_PERF_OPT_MODE;
        sens_cfg[0].cfg.acc.range = BMI2_ACC_RANGE_4G;
        sens_cfg[1].type = BMI2_ANY_MOTION;
        sens_cfg[1].cfg.any_motion.duration = 50; // intervals * 20ms = 1s
        sens_cfg[1].cfg.any_motion.threshold = 0xAA; // default value = 83mg
        sens_cfg[1].cfg.any_motion.select_x = 1;
        sens_cfg[1].cfg.any_motion.select_y = 1;
        sens_cfg[1].cfg.any_motion.select_z = 1;

        struct bmi2_sens_int_config feat_cfg[1];
        feat_cfg[0].type = BMI2_ANY_MOTION;
        feat_cfg[0].hw_int_pin = BMI2_INT1;

        rslt = bmi2_set_int_pin_config(&int_pin_cfg, dev);
        if (rslt != BMI2_OK) {
            Serial.print("Failed to set int pin config: ");
            Serial.println(rslt);
            return rslt;
        }

        rslt = bmi270_set_sensor_config(sens_cfg, 2, dev);
        if (rslt != BMI2_OK) {
            Serial.print("Failed to set sensor config: ");
            Serial.println(rslt);
            return rslt;
        }

        rslt = bmi270_sensor_enable(sens_list, 2, dev);
        if (rslt != BMI2_OK) {
            Serial.print("Failed to enable sensor: ");
            Serial.println(rslt);
            return rslt;
        }

        rslt = bmi270_map_feat_int(feat_cfg, 1, dev);
        if (rslt != BMI2_OK) {
            Serial.print("Failed to map feature int: ");
            Serial.println(rslt);
            return rslt;
        }
    } else if (type == IMU_MEASUREMENT) {
        uint8_t sens_list[2] = { BMI2_GYRO, BMI2_ACCEL };

        struct bmi2_sens_config sens_cfg[2];
        sens_cfg[0].type = BMI2_GYRO;
        sens_cfg[0].cfg.gyr.filter_perf = BMI2_PERF_OPT_MODE;
        sens_cfg[0].cfg.gyr.bwp = BMI2_GYR_OSR2_MODE;
        sens_cfg[0].cfg.gyr.odr = BMI2_GYR_ODR_200HZ;
        sens_cfg[0].cfg.gyr.range = GYRO_RANGE;
        sens_cfg[0].cfg.gyr.ois_range = BMI2_GYR_OIS_2000;
        sens_cfg[1].type = BMI2_ACCEL;
        sens_cfg[1].cfg.acc.filter_perf = BMI2_PERF_OPT_MODE;
        sens_cfg[1].cfg.acc.bwp = BMI2_ACC_OSR2_AVG2;
        sens_cfg[1].cfg.acc.odr = BMI2_ACC_ODR_200HZ;
        sens_cfg[1].cfg.acc.range = BMI2_ACC_RANGE_4G;

        rslt = bmi2_set_adv_power_save(BMI2_DISABLE, dev);
        if (rslt != BMI2_OK) {
            Serial.println("ADV power not set " + String(rslt));
            return rslt;
        }

        rslt = bmi2_set_int_pin_config(&int_pin_cfg, dev);
        if (rslt != BMI2_OK)
            return rslt;

        rslt = bmi2_map_data_int(BMI2_DRDY_INT, BMI2_INT1, dev);
        if (rslt != BMI2_OK)
            return rslt;

        rslt = bmi270_set_sensor_config(sens_cfg, 2, dev);
        if (rslt != BMI2_OK) 
            return rslt;

        rslt = bmi270_sensor_enable(sens_list, 2, dev);
        if (rslt != BMI2_OK)
            return rslt;
        Serial.println("Enabled IMU_MEASUREMENT");
    }
    Serial.print("Successfully registered: ");
    Serial.println(rslt);
    return rslt;
}

#ifdef TARGET_ARDUINO_NANO33BLE
ImuSensor imuMeasurementSensor(IMU_MEASUREMENT, Wire1);
//ImuSensor imuWakeSystemSensor(IMU_WAKE_SYSTEM, Wire1);
#else
ImuSensor imuMeasurementSensor(IMU_MEASUREMENT, Wire);
ImuSensor imuWakeSystemSensor(IMU_WAKE_SYSTEM, Wire);
#endif

void enableImuMeasurementSensor() {
    imuMeasurementSensor.begin();
}

void disableImuMeasurementSensor() {
    uint8_t sens_list[1] = { BMI2_GYRO };
    bmi270_sensor_disable(sens_list, 1, imuMeasurementSensor.dev);
}

void enableAccelAnyMotion() {
    Serial.println("[DEBUG] Registering interrupt handler...");
    //imuWakeSystemSensor.onInterrupt(imuInterrupt);
    
    Serial.println("[DEBUG] Calling begin()...");
    //int beginStatus = imuWakeSystemSensor.begin();
    Serial.print("[DEBUG] begin() returned: ");
    //Serial.println(beginStatus);
    
    delay(200);
    Serial.println("[DEBUG] Any Motion ready - waiting for interrupts");
}

void disableAccelAnyMotion() {
    //imuWakeSystemSensor.onInterrupt(nullptr);

    uint8_t sens_list[2] = { BMI2_ACCEL, BMI2_ANY_MOTION };
    //bmi270_sensor_disable(sens_list, 2, imuWakeSystemSensor.dev);
}