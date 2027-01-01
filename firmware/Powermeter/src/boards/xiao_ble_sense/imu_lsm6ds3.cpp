#include "imu_lsm6ds3.h"
#include "../../debug/debug_serial.h"
#include <Wire.h>

#if defined(BOARD_XIAO_BLE_SENSE)

ImuLsm6ds3::ImuLsm6ds3(uint8_t address)
    : lsm(I2C_MODE, address) {

    // Must match full-scale ranges written in enableMeasurement(), since
    // lsm.calcAccel/calcGyro scale raw values using these fields.
    lsm.settings.accelRange = 4;   // ±4g
    lsm.settings.gyroRange = 1000; // ±1000 dps (~166.7 RPM max)
}

bool ImuLsm6ds3::begin() {
    DEBUG_PRINTLN("Initializing Seeed LSM6DS3 IMU...");
    if (lsm.begin() != 0) {
        DEBUG_PRINTLN("Failed to initialize LSM6DS3!");
        return false;
    }
    Wire1.setClock(400000);
    DEBUG_PRINTLN("LSM6DS3 initialized successfully.");
    return true;
}

bool ImuLsm6ds3::readCrankMotion(float& ax, float& ay, float& gz) {
    uint8_t buf[6] = {0};
    if (lsm.readRegisterRegion(buf, LSM6DS3_ACC_GYRO_OUTZ_L_G, sizeof(buf)) != IMU_SUCCESS) {
        return false;
    }

    const int16_t gzRaw = static_cast<int16_t>(static_cast<uint16_t>(buf[0]) | (static_cast<uint16_t>(buf[1]) << 8));
    const int16_t axRaw = static_cast<int16_t>(static_cast<uint16_t>(buf[2]) | (static_cast<uint16_t>(buf[3]) << 8));
    const int16_t ayRaw = static_cast<int16_t>(static_cast<uint16_t>(buf[4]) | (static_cast<uint16_t>(buf[5]) << 8));

    gz = -lsm.calcGyro(gzRaw);
    ax = lsm.calcAccel(axRaw);
    ay = lsm.calcAccel(ayRaw);
    return true;
}

void ImuLsm6ds3::enableMeasurement() {
    // Ensure BDU = 1 and IF_INC = 1 (0x44) for tear-free multi-byte burst reads
    lsm.writeRegister(LSM6DS3_ACC_GYRO_CTRL3_C, 0x44);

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
