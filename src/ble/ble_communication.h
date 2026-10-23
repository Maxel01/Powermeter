#pragma once
#include <Arduino.h>
#include <ArduinoBLE.h>

// Timing constants
const uint32_t BLE_INTERVAL_MS     = 250;   // 4 Hz BLE update rate
const uint32_t BATTERY_INTERVAL_MS = 30000; // 30s battery update interval

// Bluetooth SIG Sensor Location (0x2A5D) values relevant for crank powermeters
enum class SensorLocation : uint8_t {
    Other       = 0,
    LeftCrank   = 5,
    RightCrank  = 6,
    CrankSpider = 13 // Dual-sided crank spider / crankset
};

// Cycling Power Feature (0x2A65) 32-bit bitmask flags
namespace BleCpsFeature {
    const uint32_t PedalPowerBalanceSupported   = (1UL << 0);
    const uint32_t CrankRevolutionDataSupported = (1UL << 3);
}

// Cycling Power Measurement (0x2A63) 16-bit bitmask flags
namespace BleCpsMeasurementFlags {
    const uint16_t PedalPowerBalancePresent   = (1U << 0);
    const uint16_t PedalPowerBalanceReference = (1U << 1); // 0 = Left pedal
    const uint16_t CrankRevolutionDataPresent = (1U << 5);
}

void enableBLEAdvertising();
void updateBleSensorFeatures(bool dualSided, bool leftConnected, bool rightConnected);
void updateCyclingPowerMeasurementCharacteristic(int16_t power, uint16_t crankRevolutions, uint16_t lastCrankTimestamp, bool hasBalance = false, uint8_t pedalBalancePercent = 50);
void updateBatteryLevel(uint8_t batteryLevel);
void disableBLEAdvertising();