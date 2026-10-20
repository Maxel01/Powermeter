#pragma once
#include <Arduino.h>
#include <ArduinoBLE.h>

const uint32_t BLE_INTERVAL_MS = 250; // 4 Hz BLE update rate

void enableBLEAdvertising();
void updateCyclingPowerMeasurementCharacteristic(int16_t power, uint16_t crankRevolutions, uint16_t lastCrankTimestamp);
void disableBLEAdvertising();