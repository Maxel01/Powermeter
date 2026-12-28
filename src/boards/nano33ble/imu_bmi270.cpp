#include "imu_bmi270.h"
#include "../../debug/debug_serial.h"

#if defined(ARDUINO_ARDUINO_NANO33BLE) || defined(TARGET_ARDUINO_NANO33BLE) || defined(BOARD_NANO_33_BLE)

#define GYRO_RANGE (BMI2_GYR_RANGE_2000)
#define GYRO_SCALE (1 << GYRO_RANGE)

ImuBmi270::ImuBmi270(TwoWire& wire)
    : BoschSensorClass(wire),
      currentMode(MODE_MEASUREMENT),
      bmiDev(nullptr),
      motionCallback(nullptr) {
}

bool ImuBmi270::begin() {
    DEBUG_PRINTLN("Begin ImuBmi270 Sensor...");
    int retVal = BoschSensorClass::begin();
    if (retVal == 1) {
        Wire1.setClock(400000);
    }
    DEBUG_PRINT("ImuBmi270 begin status: ");
    DEBUG_PRINTLN(retVal);
    return (retVal == 1);
}

int ImuBmi270::accelerationAvailable() {
    return BoschSensorClass::accelerationAvailable();
}

int ImuBmi270::readAcceleration(float& x, float& y, float& z) {
    return BoschSensorClass::readAcceleration(x, y, z);
}

int ImuBmi270::gyroscopeAvailable() {
    return BoschSensorClass::gyroscopeAvailable();
}

int ImuBmi270::readGyroscope(float& x, float& y, float& z) {
    int retVal = BoschSensorClass::readGyroscope(x, y, z);
    x /= GYRO_SCALE;
    y /= GYRO_SCALE;
    z /= GYRO_SCALE;
    return retVal;
}

int8_t ImuBmi270::configure_sensor(struct bmi2_dev* dev) {
    this->bmiDev = dev;
    int8_t rslt = BMI2_OK;

    struct bmi2_int_pin_config int_pin_cfg;
    int_pin_cfg.pin_type = BMI2_INT1;
    int_pin_cfg.int_latch = BMI2_INT_NON_LATCH;
    int_pin_cfg.pin_cfg[0].lvl = BMI2_INT_ACTIVE_HIGH;
    int_pin_cfg.pin_cfg[0].od = BMI2_INT_PUSH_PULL;
    int_pin_cfg.pin_cfg[0].output_en = BMI2_INT_OUTPUT_ENABLE;
    int_pin_cfg.pin_cfg[0].input_en = BMI2_INT_INPUT_DISABLE;

    if (currentMode == MODE_WAKE_MOTION) {
        uint8_t sens_list[2] = { BMI2_ACCEL, BMI2_ANY_MOTION };

        struct bmi2_sens_config sens_cfg[2];
        sens_cfg[0].type = BMI2_ACCEL;
        sens_cfg[0].cfg.acc.bwp = BMI2_ACC_OSR2_AVG2;
        sens_cfg[0].cfg.acc.odr = BMI2_ACC_ODR_50HZ;
        sens_cfg[0].cfg.acc.filter_perf = BMI2_POWER_OPT_MODE;
        sens_cfg[0].cfg.acc.range = BMI2_ACC_RANGE_4G;
        sens_cfg[1].type = BMI2_ANY_MOTION;
        sens_cfg[1].cfg.any_motion.duration = 20; // 20 * 20ms = 400ms
        sens_cfg[1].cfg.any_motion.threshold = 0xAA; // default threshold
        sens_cfg[1].cfg.any_motion.select_x = 1;
        sens_cfg[1].cfg.any_motion.select_y = 1;
        sens_cfg[1].cfg.any_motion.select_z = 1;

        struct bmi2_sens_int_config feat_cfg[1];
        feat_cfg[0].type = BMI2_ANY_MOTION;
        feat_cfg[0].hw_int_pin = BMI2_INT1;

        // Must disable advance power save before updating feature configs
        rslt = bmi2_set_adv_power_save(BMI2_DISABLE, dev);
        if (rslt != BMI2_OK) return rslt;

        // Explicitly unmap all data interrupts (DRDY, FIFO) by clearing register 0x58
        uint8_t no_data_int = 0;
        rslt = bmi2_set_regs(BMI2_INT_MAP_DATA_ADDR, &no_data_int, 1, dev);
        if (rslt != BMI2_OK) return rslt;

        rslt = bmi2_set_int_pin_config(&int_pin_cfg, dev);
        if (rslt != BMI2_OK) return rslt;

        rslt = bmi270_set_sensor_config(sens_cfg, 2, dev);
        if (rslt != BMI2_OK) return rslt;

        rslt = bmi270_sensor_enable(sens_list, 2, dev);
        if (rslt != BMI2_OK) return rslt;

        rslt = bmi270_map_feat_int(feat_cfg, 1, dev);
        if (rslt != BMI2_OK) return rslt;

        // Clear any pending latched interrupt status
        uint16_t int_status = 0;
        bmi2_get_int_status(&int_status, dev);

        // Re-enable advance power save for lowest power in idle (~14 uA)
        rslt = bmi2_set_adv_power_save(BMI2_ENABLE, dev);
    } else {
        // MODE_MEASUREMENT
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
        if (rslt != BMI2_OK) return rslt;

        rslt = bmi2_set_int_pin_config(&int_pin_cfg, dev);
        if (rslt != BMI2_OK) return rslt;

        rslt = bmi2_map_data_int(BMI2_DRDY_INT, BMI2_INT1, dev);
        if (rslt != BMI2_OK) return rslt;

        rslt = bmi270_set_sensor_config(sens_cfg, 2, dev);
        if (rslt != BMI2_OK) return rslt;

        rslt = bmi270_sensor_enable(sens_list, 2, dev);
        if (rslt != BMI2_OK) return rslt;
    }

    return rslt;
}

void ImuBmi270::enableMeasurement() {
    currentMode = MODE_MEASUREMENT;
    if (bmiDev) {
        configure_sensor(bmiDev);
    } else {
        begin();
    }
}

void ImuBmi270::disableMeasurement() {
    if (bmiDev) {
        uint8_t no_data_int = 0;
        bmi2_set_regs(BMI2_INT_MAP_DATA_ADDR, &no_data_int, 1, bmiDev);
        uint8_t sens_list[2] = { BMI2_GYRO, BMI2_ACCEL };
        bmi270_sensor_disable(sens_list, 2, bmiDev);
        bmi2_set_adv_power_save(BMI2_ENABLE, bmiDev);
    }
}

void ImuBmi270::enableWakeOnMotion(void (*onMotionCallback)()) {
    this->motionCallback = onMotionCallback;
    currentMode = MODE_WAKE_MOTION;
    if (onMotionCallback) {
        BoschSensorClass::onInterrupt(onMotionCallback);
    }
    if (bmiDev) {
        configure_sensor(bmiDev);
    }
}

void ImuBmi270::disableWakeOnMotion() {
    this->motionCallback = nullptr;
    BoschSensorClass::onInterrupt(nullptr);
    if (bmiDev) {
        uint8_t sens_list[2] = { BMI2_ACCEL, BMI2_ANY_MOTION };
        bmi270_sensor_disable(sens_list, 2, bmiDev);
        bmi2_set_adv_power_save(BMI2_ENABLE, bmiDev);
    }
}

#endif
