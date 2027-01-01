#include "../../hal/board_config.h"

#if defined(BOARD_XIAO_BLE_SENSE)
#include "imu_lsm6ds3.h"
#include "../../hal/power_manager.h"

#include <pinDefinitions.h>
#include "nrf_gpio.h"
#include "nrf_power.h"

static ImuLsm6ds3 xiaoImu(0x6A);
IImuSensor& imu = xiaoImu;

void initBoard() {
    #if defined(NRF_POWER)
    NRF_POWER->DCDCEN = 1;
    #endif

    // Setup onboard RGB LED (Active-LOW: HIGH = off, LOW = on)
    pinMode(LEDR, OUTPUT);
    pinMode(LEDG, OUTPUT);
    pinMode(LEDB, OUTPUT);
    digitalWrite(LEDR, HIGH);
    digitalWrite(LEDG, HIGH);
    digitalWrite(LEDB, HIGH);

    // Enable power rail for onboard LSM6DS3TR-C IMU on Seeed Studio XIAO BLE Sense
    pinMode(PIN_LSM6DS3TR_C_POWER, OUTPUT);
    digitalWrite(PIN_LSM6DS3TR_C_POWER, HIGH);

    // Set battery charge current to 100mA (default is 50mA)
    // Pulling P0.13 (HICHG) LOW enables the parallel resistor on the BQ25100 ISET pin
    pinMode(P0_13, OUTPUT);
    digitalWrite(P0_13, LOW);

    delay(10); // Wait for sensor power rail to stabilize
}

void setBoardLed(BoardLedColor color) {
    digitalWrite(LEDR, (color == BoardLedColor::Red || color == BoardLedColor::Yellow) ? LOW : HIGH);
    digitalWrite(LEDG, (color == BoardLedColor::Green || color == BoardLedColor::Yellow) ? LOW : HIGH);
    digitalWrite(LEDB, (color == BoardLedColor::Blue) ? LOW : HIGH);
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

uint32_t getBoardWakePin() {
    return static_cast<uint32_t>(digitalPinToPinName(PIN_LSM6DS3TR_C_INT1));
}

void prepareBoardForSystemOff() {
    // Optional: send QSPI flash Deep Power-Down (0xB9, ~15-25 uA savings) here if
    // real current measurements confirm the board is already in the low-uA baseline.
#if defined(PIN_VBAT_ENABLE)
    disconnectGpioPin(PIN_VBAT_ENABLE);
#endif
    if (!nrf_power_usbregstatus_vbusdet_get()) {
        nrf_gpio_cfg_default(static_cast<uint32_t>(P0_13));
    }
}

#endif
