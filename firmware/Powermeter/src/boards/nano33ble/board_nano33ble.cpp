#include "../../hal/board_config.h"

#if defined(BOARD_NANO_33_BLE)
#include "imu_bmi270.h"

static ImuBmi270 nanoImu(Wire1);
IImuSensor& imu = nanoImu;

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
}

void setBoardLed(BoardLedColor color) {
    digitalWrite(LEDR, (color == BoardLedColor::Red || color == BoardLedColor::Yellow) ? LOW : HIGH);
    digitalWrite(LEDG, (color == BoardLedColor::Green || color == BoardLedColor::Yellow) ? LOW : HIGH);
    digitalWrite(LEDB, (color == BoardLedColor::Blue) ? LOW : HIGH);
}

uint8_t getBatteryLevel() {
    // Arduino Nano 33 BLE has no onboard battery divider or LiPo circuit.
    // Default to 100% (or could be wired to an analog pin with custom divider).
    return 100;
}

uint32_t getBoardWakePin() {
    return static_cast<uint32_t>(P0_11);
}

void prepareBoardForSystemOff() {
#if defined(LED_PWR)
    pinMode(LED_PWR, OUTPUT);
    digitalWrite(LED_PWR, LOW);
#endif
}

#endif
