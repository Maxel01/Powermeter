#include "imu_lsm6ds3.h"
#include "../../hal/debug_serial.h"

#if defined(BOARD_XIAO_BLE_SENSE)

ImuLsm6ds3::ImuLsm6ds3(uint8_t address)
    : lsm(I2C_MODE, address),
      motionCallback(nullptr),
      interruptPin(-1),
      interruptAttached(false) {
#if defined(PIN_LSM6DS3TR_C_INT1)
    interruptPin = PIN_LSM6DS3TR_C_INT1;
#elif defined(LSM6DS3TR_C_INT1)
    interruptPin = LSM6DS3TR_C_INT1;
#endif

    // Pre-configure initial settings
    lsm.settings.accelRange = 4;        // ±4g
    lsm.settings.accelSampleRate = 208; // 208 Hz
    lsm.settings.gyroRange = 2000;      // ±2000 dps
    lsm.settings.gyroSampleRate = 208;  // 208 Hz
}

bool ImuLsm6ds3::begin() {
    DEBUG_PRINTLN("Initializing Seeed LSM6DS3 IMU...");
    if (lsm.begin() != 0) {
        DEBUG_PRINTLN("Failed to initialize LSM6DS3!");
        return false;
    }
    DEBUG_PRINTLN("LSM6DS3 initialized successfully.");
    return true;
}

int ImuLsm6ds3::accelerationAvailable() {
    uint8_t status = 0;
    if (lsm.readRegister(&status, LSM6DS3_ACC_GYRO_STATUS_REG) == 0) {
        // Bit 0: XLDA (accelerometer new data available)
        return (status & 0x01) ? 1 : 0;
    }
    return 0;
}

int ImuLsm6ds3::readAcceleration(float& x, float& y, float& z) {
    x = lsm.readFloatAccelX();
    y = -lsm.readFloatAccelY();
    z = lsm.readFloatAccelZ();
    return 1;
}

int ImuLsm6ds3::gyroscopeAvailable() {
    uint8_t status = 0;
    if (lsm.readRegister(&status, LSM6DS3_ACC_GYRO_STATUS_REG) == 0) {
        // Bit 1: GDA (gyroscope new data available)
        return (status & 0x02) ? 1 : 0;
    }
    return 0;
}

int ImuLsm6ds3::readGyroscope(float& x, float& y, float& z) {
    x = lsm.readFloatGyroX();
    y = lsm.readFloatGyroY();
    z = lsm.readFloatGyroZ();
    return 1;
}

void ImuLsm6ds3::enableMeasurement() {
    // Fast register write (~0.1 ms, without re-running full beginCore delay)
    // 208 Hz, ±4g Accelerometer, 100 Hz Anti-Aliasing Filter
    lsm.writeRegister(LSM6DS3_ACC_GYRO_CTRL1_XL, LSM6DS3_ACC_GYRO_ODR_XL_208Hz | LSM6DS3_ACC_GYRO_FS_XL_4g | LSM6DS3_ACC_GYRO_BW_XL_100Hz);

    // 208 Hz, ±2000 dps Gyroscope
    lsm.writeRegister(LSM6DS3_ACC_GYRO_CTRL2_G, LSM6DS3_ACC_GYRO_ODR_G_208Hz | LSM6DS3_ACC_GYRO_FS_G_2000dps);

    // Disable wake-up routing on INT1
    lsm.writeRegister(LSM6DS3_ACC_GYRO_MD1_CFG, LSM6DS3_ACC_GYRO_INT1_WU_DISABLED);
}

void ImuLsm6ds3::disableMeasurement() {
    // True Power-Down mode: ODR = 0 on both sensors
    lsm.writeRegister(LSM6DS3_ACC_GYRO_CTRL2_G, LSM6DS3_ACC_GYRO_ODR_G_POWER_DOWN);
    lsm.writeRegister(LSM6DS3_ACC_GYRO_CTRL1_XL, LSM6DS3_ACC_GYRO_ODR_XL_POWER_DOWN);
}

void ImuLsm6ds3::enableWakeOnMotion(void (*onMotionCallback)()) {
    this->motionCallback = onMotionCallback;

    // 1. Power down Gyroscope
    lsm.writeRegister(LSM6DS3_ACC_GYRO_CTRL2_G, LSM6DS3_ACC_GYRO_ODR_G_POWER_DOWN);

    // 2. Accelerometer in Low-Power 52 Hz Mode, ±4g
    lsm.writeRegister(LSM6DS3_ACC_GYRO_CTRL1_XL, LSM6DS3_ACC_GYRO_ODR_XL_52Hz | LSM6DS3_ACC_GYRO_FS_XL_4g);

    // 3. Enable basic interrupts & slope filter (0x90 = INTERRUPTS_ENABLE | SLOPE_FDS)
    lsm.writeRegister(LSM6DS3_ACC_GYRO_TAP_CFG1, 0x90);

    // 4. Set Wake-up threshold (1 LSB ~ 62.5 mg; 0x04 ~ 250 mg) and 1 ODR duration
    lsm.writeRegister(LSM6DS3_ACC_GYRO_WAKE_UP_THS, 0x04);
    lsm.writeRegister(LSM6DS3_ACC_GYRO_WAKE_UP_DUR, 0x01);

    // 5. Route wake-up interrupt to INT1
    lsm.writeRegister(LSM6DS3_ACC_GYRO_MD1_CFG, LSM6DS3_ACC_GYRO_INT1_WU_ENABLED);

    // 6. Attach hardware pin interrupt once.
    // Note: In Seeeduino mbed core 2.9.3, detachInterrupt() has a known bug where it deletes
    // the InterruptIn object without clearing the pointer to nullptr, causing a fatal double-free
    // crash when attachInterrupt() is called again. By attaching once and enabling/disabling
    // interrupts at the IMU register level (MD1_CFG), detachInterrupt() is avoided completely.
    if (onMotionCallback && interruptPin >= 0 && !interruptAttached) {
        attachInterrupt(digitalPinToInterrupt(interruptPin), onMotionCallback, RISING);
        interruptAttached = true;
    }
}

void ImuLsm6ds3::disableWakeOnMotion() {
    this->motionCallback = nullptr;

    // Disable wake-up routing to INT1 and power down accelerometer.
    // Note: We do NOT call detachInterrupt() here to prevent the mbed core double-free bug.
    // Disabling INT1_WU on the LSM6DS3 prevents INT1 from being asserted.
    lsm.writeRegister(LSM6DS3_ACC_GYRO_MD1_CFG, LSM6DS3_ACC_GYRO_INT1_WU_DISABLED);
    lsm.writeRegister(LSM6DS3_ACC_GYRO_CTRL1_XL, LSM6DS3_ACC_GYRO_ODR_XL_POWER_DOWN);
}

#endif
