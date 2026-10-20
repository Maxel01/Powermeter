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

    // Set battery charge current to 100mA (default is 50mA)
    // Pulling P0.13 LOW enables the parallel resistor on the BQ25100 ISET pin
    #if defined(PIN_CHARGER_SPEED)
    pinMode(PIN_CHARGER_SPEED, OUTPUT);
    digitalWrite(PIN_CHARGER_SPEED, LOW);
    #elif defined(P0_13)
    pinMode(P0_13, OUTPUT);
    digitalWrite(P0_13, LOW);
    #endif

    delay(10); // Wait for sensor power rail to stabilize
}

uint8_t getBatteryLevel() {
#if defined(PIN_VBAT) && defined(PIN_VBAT_ENABLE)
    // Enable battery divider circuit
    pinMode(PIN_VBAT_ENABLE, OUTPUT);
    digitalWrite(PIN_VBAT_ENABLE, LOW); // LOW turns on P-FET divider
    delay(2);

    int raw = analogRead(PIN_VBAT);

    // Disable divider to eliminate parasitic current draw
    digitalWrite(PIN_VBAT_ENABLE, HIGH);

    // XIAO nRF52840 divider factor: (1000k + 510k) / 510k = ~2.96
    // 10-bit ADC reference ~3.3V
    float voltage = (raw * 3.3f / 1023.0f) * 2.96f;

    // Map 3.3V (0%) to 4.15V (100%) for standard LiPo
    if (voltage >= 4.15f) return 100;
    if (voltage <= 3.30f) return 0;
    return (uint8_t)(((voltage - 3.30f) / (4.15f - 3.30f)) * 100.0f);
#else
    return 100;
#endif
}

#endif
