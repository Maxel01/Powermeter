#pragma once
#include <Arduino.h>
#include <ArduinoBLE.h>
#include "../hal/debug_config.h"

void enableDebugBLEAdvertising();

// 44-byte debug payload:
// [0..11]   float omega, float accAngle, float crankAngle
// [12..27]  float fLeft, float fRight, float fLeftPrev, float fLeftNext
// [28..39]  float torque, float powerInstant, float powerFiltered
// [40..43]  uint16_t crankRevolutions, uint16_t lastCrankTimestamp
void updateDebugCharacteristic(
    float omega, float accAngle, float crankAngle,
    float fLeft, float fRight, float fLeftPrev, float fLeftNext,
    float torque, float powerInstant, float powerFiltered,
    uint16_t crankRevolutions, uint16_t lastCrankTimestamp
);