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

// 20-byte raw HX711 debug payload (emitted only while calibration is active;
// remaining partial batch is flushed immediately when calibration finishes):
// [0..3]   int32_t  rawLeft
// [4..7]   int32_t  rawRight
// [8..11]  float    omega [rad/s]
// [12..15] uint32_t timestampMs (MCU millis())
// [16]     uint8_t  updatedMask (bit 0 = Left updated, bit 1 = Right updated)
// [17..19] uint8_t  reserved[3] (0)
void updateDebugRawCharacteristic(
    bool captureSample,
    bool flushNow,
    bool leftUpdated, long rawLeft,
    bool rightUpdated, long rawRight,
    float omega,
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

inline void updateDebugRawCharacteristic(
    bool, bool,
    bool, long,
    bool, long,
    float,
    uint32_t
) {}
#endif
