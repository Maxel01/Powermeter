#pragma once
#include <Arduino.h>
#include "debug_config.h"

#if DEBUG_VIA_BLE
#include <ArduinoBLE.h>

void enableDebugBLEAdvertising();

// 48-byte debug payload:
// [0..11]   float omega, float accAngle, float crankAngle
// [12..27]  float fLeft, float fRight, float fLeftPrev, float fLeftNext
// [28..39]  float torque, float powerInstant, float powerFiltered
// [40..43]  uint16_t crankRevolutions, uint16_t lastCrankTimestamp
// [44..47]  uint32_t timestampMs (MCU millis())
void updateDebugCharacteristic(
    float omega, float accAngle, float crankAngle,
    float fLeft, float fRight, float fLeftPrev, float fLeftNext,
    float torque, float powerInstant, float powerFiltered,
    uint16_t crankRevolutions, uint16_t lastCrankTimestamp,
    uint32_t timestampMs
);
#else
inline void enableDebugBLEAdvertising() {}

inline void updateDebugCharacteristic(
    float, float, float,
    float, float, float, float,
    float, float, float,
    uint16_t, uint16_t,
    uint32_t
) {}
#endif
