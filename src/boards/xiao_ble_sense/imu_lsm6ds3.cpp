#include "imu_lsm6ds3.h"

#if defined(BOARD_XIAO_BLE_SENSE)

ImuLsm6ds3::ImuLsm6ds3(uint8_t address)
    : lsm(I2C_MODE, address),
      motionCallback(nullptr),
      interruptPin(-1) {
#if defined(PIN_LSM6DS3TR_C_INT1)
    interruptPin = PIN_LSM6DS3TR_C_INT1;
#elif defined(LSM6DS3TR_C_INT1)
    interruptPin = LSM6DS3TR_C_INT1;
#endif
}

bool ImuLsm6ds3::begin() {
    Serial.println("Initializing Seeed LSM6DS3 IMU...");
    if (lsm.begin() != 0) {
        Serial.println("Failed to initialize LSM6DS3!");
        return false;
    }
    Serial.println("LSM6DS3 initialized successfully.");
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
    z = lsm.readFloatGyroZ();
    return 1;
}

void ImuLsm6ds3::enableMeasurement() {
    lsm.begin();
}

void ImuLsm6ds3::disableMeasurement() {
    // Gyro power down can be set via register if needed
}

void ImuLsm6ds3::enableWakeOnMotion(void (*onMotionCallback)()) {
    this->motionCallback = onMotionCallback;
    if (onMotionCallback && interruptPin >= 0) {
        attachInterrupt(digitalPinToInterrupt(interruptPin), onMotionCallback, RISING);
    }
}

void ImuLsm6ds3::disableWakeOnMotion() {
    if (interruptPin >= 0) {
        detachInterrupt(digitalPinToInterrupt(interruptPin));
    }
    this->motionCallback = nullptr;
}

#endif
