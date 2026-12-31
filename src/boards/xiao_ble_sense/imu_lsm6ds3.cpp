#include "imu_lsm6ds3.h"
#include "../../debug/debug_serial.h"

#if defined(BOARD_XIAO_BLE_SENSE)

ImuLsm6ds3::ImuLsm6ds3(uint8_t address)
    : lsm(I2C_MODE, address) {

    // Must match full-scale ranges written in enableMeasurement(), since
    // lsm.readFloatAccel*/readFloatGyro* scale raw values using these fields.
    lsm.settings.accelRange = 4;   // ±4g
    lsm.settings.gyroRange = 1000; // ±1000 dps (~166.7 RPM max)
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
    y = lsm.readFloatAccelY();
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
    z = -lsm.readFloatGyroZ();
    return 1;
}

void ImuLsm6ds3::enableMeasurement() {
    // Restore Accelerometer High-Performance mode (XL_HM_MODE = 0 in CTRL6_C)
    uint8_t ctrl6 = 0;
    lsm.readRegister(&ctrl6, LSM6DS3_ACC_GYRO_CTRL6_C);
    lsm.writeRegister(LSM6DS3_ACC_GYRO_CTRL6_C, ctrl6 & ~LSM6DS3_ACC_GYRO_LP_XL_ENABLED);

    // Fast register write (~0.1 ms, without re-running full beginCore delay)
    // 104 Hz, ±4g Accelerometer, 50 Hz Anti-Aliasing Filter
    lsm.writeRegister(LSM6DS3_ACC_GYRO_CTRL1_XL, LSM6DS3_ACC_GYRO_ODR_XL_104Hz | LSM6DS3_ACC_GYRO_FS_XL_4g | LSM6DS3_ACC_GYRO_BW_XL_50Hz);

    // 104 Hz, ±1000 dps Gyroscope
    lsm.writeRegister(LSM6DS3_ACC_GYRO_CTRL2_G, LSM6DS3_ACC_GYRO_ODR_G_104Hz | LSM6DS3_ACC_GYRO_FS_G_1000dps);

    // Disable wake-up routing on INT1 and embedded interrupt engine
    lsm.writeRegister(LSM6DS3_ACC_GYRO_MD1_CFG, LSM6DS3_ACC_GYRO_INT1_WU_DISABLED);
    lsm.writeRegister(LSM6DS3_ACC_GYRO_TAP_CFG1, 0x00);
}

void ImuLsm6ds3::disableMeasurement() {
    // True Power-Down mode: ODR = 0 on both sensors
    lsm.writeRegister(LSM6DS3_ACC_GYRO_CTRL2_G, LSM6DS3_ACC_GYRO_ODR_G_POWER_DOWN);
    lsm.writeRegister(LSM6DS3_ACC_GYRO_CTRL1_XL, LSM6DS3_ACC_GYRO_ODR_XL_POWER_DOWN);
}

void ImuLsm6ds3::clearWakeInterrupt() {
    uint8_t wakeSrc = 0;
    lsm.readRegister(&wakeSrc, LSM6DS3_ACC_GYRO_WAKE_UP_SRC);
}

void ImuLsm6ds3::enableWakeOnMotion() {
    // Disable INT1 wake routing while reconfiguring and settling the slope filter
    lsm.writeRegister(LSM6DS3_ACC_GYRO_MD1_CFG, LSM6DS3_ACC_GYRO_INT1_WU_DISABLED);
    lsm.writeRegister(LSM6DS3_ACC_GYRO_CTRL2_G, LSM6DS3_ACC_GYRO_ODR_G_POWER_DOWN);

    // Accelerometer in Low-Power 26 Hz Mode, ±4g (~40 uA)
    uint8_t ctrl6 = 0;
    lsm.readRegister(&ctrl6, LSM6DS3_ACC_GYRO_CTRL6_C);
    lsm.writeRegister(LSM6DS3_ACC_GYRO_CTRL6_C, ctrl6 | LSM6DS3_ACC_GYRO_LP_XL_ENABLED);
    lsm.writeRegister(LSM6DS3_ACC_GYRO_CTRL1_XL, LSM6DS3_ACC_GYRO_ODR_XL_26Hz | LSM6DS3_ACC_GYRO_FS_XL_4g);

    // Enable slope filter (INTERRUPTS_ENABLE | SLOPE_FDS), ~250 mg threshold, 1 ODR duration
    lsm.writeRegister(LSM6DS3_ACC_GYRO_TAP_CFG1, 0x90);
    lsm.writeRegister(LSM6DS3_ACC_GYRO_WAKE_UP_THS, 0x04);
    lsm.writeRegister(LSM6DS3_ACC_GYRO_WAKE_UP_DUR, 1U << LSM6DS3_ACC_GYRO_WAKE_DUR_POSITION);

    // Wait > 2 ODR cycles at 26 Hz so slope filter settles on 1g gravity before routing INT1
    delay(90);
    clearWakeInterrupt();
    lsm.writeRegister(LSM6DS3_ACC_GYRO_MD1_CFG, LSM6DS3_ACC_GYRO_INT1_WU_ENABLED);
}

void ImuLsm6ds3::disableWakeOnMotion() {
    lsm.writeRegister(LSM6DS3_ACC_GYRO_MD1_CFG, LSM6DS3_ACC_GYRO_INT1_WU_DISABLED);
    lsm.writeRegister(LSM6DS3_ACC_GYRO_TAP_CFG1, 0x00);
    lsm.writeRegister(LSM6DS3_ACC_GYRO_CTRL1_XL, LSM6DS3_ACC_GYRO_ODR_XL_POWER_DOWN);
}

#endif
