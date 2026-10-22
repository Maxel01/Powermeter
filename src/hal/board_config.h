#pragma once
#include <Arduino.h>
#include "imu_interface.h"

// Board identification
#if defined(ARDUINO_SEEED_XIAO_NRF52840_SENSE) || defined(SEEED_XIAO_NRF52840_SENSE) || defined(TARGET_SEEED_XIAO_NRF52840_SENSE)
    #define BOARD_XIAO_BLE_SENSE 1
#elif defined(TARGET_ARDUINO_NANO33BLE) || defined(ARDUINO_ARDUINO_NANO33BLE)
    #define BOARD_NANO_33_BLE 1
#else
    // Default fallback to Nano 33 BLE
    #define BOARD_NANO_33_BLE 1
#endif

// Hardware pin mappings for HX711 Load Cell Amplifier
#if defined(BOARD_XIAO_BLE_SENSE)
    // Seeed Studio XIAO BLE Sense wiring:
    // GND -> GND
    // VCC -> 3V3
    // DT  -> D2
    // SCK -> D3
    #ifndef PIN_HX711_DT
    #define PIN_HX711_DT D2
    #endif
    #ifndef PIN_HX711_SCK
    #define PIN_HX711_SCK D3
    #endif
#else
    // Arduino Nano 33 BLE Rev2 wiring:
    // GND -> GND
    // VCC -> 5V (or 3.3V)
    // DT  -> D2
    // SCK -> D3
    #ifndef PIN_HX711_DT
    #define PIN_HX711_DT 2
    #endif
    #ifndef PIN_HX711_SCK
    #define PIN_HX711_SCK 3
    #endif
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
    Blue
};

void setBoardLed(BoardLedColor color);
