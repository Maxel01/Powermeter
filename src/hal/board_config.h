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

// Hardware pin mappings & wiring for HX711 Load Cell Amplifiers (Left & Right crank)
#if defined(BOARD_XIAO_BLE_SENSE)
    // Seeed Studio XIAO BLE Sense wiring:
    // Power rails (shared for both HX711):
    //   HX711 GND -> XIAO GND
    //   HX711 VCC -> XIAO 3V3
    //
    // Left crank HX711:
    //   DT  -> D2
    //   SCK -> D3
    //
    // Right crank HX711:
    //   DT  -> D4
    //   SCK -> D3 (Shared SCK with Left crank)
    #ifndef PIN_HX711_L_DT
    #define PIN_HX711_L_DT D2
    #endif
    #ifndef PIN_HX711_L_SCK
    #define PIN_HX711_L_SCK D3
    #endif

    #ifndef PIN_HX711_R_DT
    #define PIN_HX711_R_DT D4
    #endif
    #ifndef PIN_HX711_R_SCK
    #define PIN_HX711_R_SCK D3 // Shared SCK by default
    #endif
#else
    // Arduino Nano 33 BLE Rev2 wiring:
    // Power rails (shared for both HX711):
    //   HX711 GND -> Nano GND
    //   HX711 VCC -> Nano 3.3V (or 5V if HX711 board has an onboard 3.3V LDO)
    //
    // Left crank HX711:
    //   DT  -> D2 (Digital Pin 2)
    //   SCK -> D3 (Digital Pin 3)
    //
    // Right crank HX711:
    //   DT  -> D4 (Digital Pin 4)
    //   SCK -> D3 (Digital Pin 3, shared with Left crank SCK)
    #ifndef PIN_HX711_L_DT
    #define PIN_HX711_L_DT 2
    #endif
    #ifndef PIN_HX711_L_SCK
    #define PIN_HX711_L_SCK 3
    #endif

    #ifndef PIN_HX711_R_DT
    #define PIN_HX711_R_DT 4
    #endif
    #ifndef PIN_HX711_R_SCK
    #define PIN_HX711_R_SCK 3 // Shared SCK by default
    #endif
#endif

// Backward compatibility defines
#ifndef PIN_HX711_DT
#define PIN_HX711_DT PIN_HX711_L_DT
#endif
#ifndef PIN_HX711_SCK
#define PIN_HX711_SCK PIN_HX711_L_SCK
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
