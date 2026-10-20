#pragma once
#include <Arduino.h>
#include <ArduinoBLE.h>

const uint32_t BLE_INTERVAL_MS = 250; // 4 Hz BLE update rate
const uint32_t BATTERY_INTERVAL_MS = 30000; // 30s battery update interval

void enableBLEAdvertising();
void updateCyclingPowerMeasurementCharacteristic(int16_t power, uint16_t crankRevolutions, uint16_t lastCrankTimestamp);
void updateBatteryLevel(uint8_t batteryLevel);
void disableBLEAdvertising();