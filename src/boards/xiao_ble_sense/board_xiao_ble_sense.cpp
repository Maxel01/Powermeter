#include "../../hal/board_config.h"

#if defined(BOARD_XIAO_BLE_SENSE)
#include "imu_lsm6ds3.h"

static ImuLsm6ds3 xiaoImu(0x6A);
IImuSensor& imu = xiaoImu;

void initBoard() {
    // Enable power rail for onboard LSM6DS3TR-C IMU on Seeed Studio XIAO BLE Sense
    #if defined(PIN_LSM6DS3TR_C_POWER)
    pinMode(PIN_LSM6DS3TR_C_POWER, OUTPUT);
    digitalWrite(PIN_LSM6DS3TR_C_POWER, HIGH);
    #elif defined(LSM6DS3TR_C_POWER)
    pinMode(LSM6DS3TR_C_POWER, OUTPUT);
    digitalWrite(LSM6DS3TR_C_POWER, HIGH);
    #endif

    delay(10); // Wait for sensor power rail to stabilize
}

#endif
