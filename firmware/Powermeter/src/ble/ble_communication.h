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
    const uint32_t PedalPowerBalanceSupported           = (1UL << 0);
    const uint32_t CrankRevolutionDataSupported         = (1UL << 3);
    const uint32_t OffsetCompensationIndicatorSupported = (1UL << 8);
    const uint32_t OffsetCompensationSupported          = (1UL << 9);
    const uint32_t DistributedSystemNotSupported        = (1UL << 20); // Bits 20-21 = 0b01: Not for use in a distributed system
}

// Cycling Power Control Point (0x2A66) OpCodes
namespace BleCpsControlOpCode {
    const uint8_t StartOffsetCompensation = 0x0C;
    const uint8_t ResponseCode            = 0x20;
}

// Cycling Power Control Point (0x2A66) response values
namespace BleCpsControlResponse {
    const uint8_t Success            = 0x01;
    const uint8_t OpCodeNotSupported = 0x02;
    const uint8_t InvalidParameter   = 0x03;
    const uint8_t OperationFailed    = 0x04;
}

// Cycling Power Measurement (0x2A63) 16-bit bitmask flags
namespace BleCpsMeasurementFlags {
    const uint16_t PedalPowerBalancePresent    = (1U << 0);
    const uint16_t PedalPowerBalanceReference  = (1U << 1);  // 0 = Unknown, 1 = Left pedal
    const uint16_t CrankRevolutionDataPresent  = (1U << 5);
    const uint16_t OffsetCompensationIndicator = (1U << 12); // 1 = Offset compensation recommended
}

void enableBLEAdvertising();
void updateBleSensorFeatures(bool dualSided, bool leftConnected, bool rightConnected);
void updateCyclingPowerMeasurementCharacteristic(int16_t power, uint16_t crankRevolutions, uint16_t lastCrankTimestamp, bool hasBalance = false, uint8_t pedalBalanceHalfPercent = 100, bool needsOffsetCompensation = false);
bool readCyclingPowerControlPointCommand(uint8_t& opCode);
void sendCyclingPowerControlPointResponse(uint8_t requestOpCode, uint8_t responseValue, bool hasParam = false, int16_t paramValue = 0);
void updateBatteryLevel(uint8_t batteryLevel);
void disableBLEAdvertising();