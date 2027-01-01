#pragma once
#include <Arduino.h>
#include "imu_interface.h"

// Board identification & per-board pin configuration
#if defined(ARDUINO_SEEED_XIAO_NRF52840_SENSE) || defined(SEEED_XIAO_NRF52840_SENSE) || defined(TARGET_SEEED_XIAO_NRF52840_SENSE)
    #define BOARD_XIAO_BLE_SENSE 1
    #include "../boards/xiao_ble_sense/board_xiao_ble_sense.h"
#elif defined(TARGET_ARDUINO_NANO33BLE) || defined(ARDUINO_ARDUINO_NANO33BLE)
    #define BOARD_NANO_33_BLE 1
    #include "../boards/nano33ble/board_nano33ble.h"
#else
    // Default fallback to Nano 33 BLE
    #define BOARD_NANO_33_BLE 1
    #include "../boards/nano33ble/board_nano33ble.h"
#endif

// Board-level hardware initialization (e.g., sensor power rails, pullups)
void initBoard();

// Battery state of charge (percentage 0 - 100%)
uint8_t getBatteryLevel();

// Global IMU instance reference implemented by the active board driver
extern IImuSensor& imu;

// Hardware status RGB LED
enum class BoardLedColor {
    Off,
    Red,
    Green,
    Blue,
    Yellow
};

void setBoardLed(BoardLedColor color);

// Board-specific low-power hooks (implemented by the active board driver)
uint32_t getBoardWakePin();
void prepareBoardForSystemOff();
