#include "state_management.h"

PMState state = PMState::NotSet;
volatile bool wakeRequested = false;
unsigned long bleStartTime = 0;

const uint32_t BLE_INTERVAL_MS   = 250;   // 4Hz
unsigned long lastBleMs = 0;

const char* toString(PMState s) {
    switch (s) {
        case PMState::NotSet:       return "NotSet";
        case PMState::Idle:         return "Idle";
        case PMState::Advertising:  return "Advertising";
        case PMState::Measuring:    return "Measuring";
        default:                    return "Unknown";
    }
}

void loopState() {
    if(state == PMState::Advertising) {
        BLEDevice central = BLE.central();
        BLE.poll();

        if(central.connected()) {
            enterMeasuring();
        }
        if(bleStartTime > 0 && millis() - bleStartTime > 30000) { // timeout after 30s
            enterIdle();
        }
    } else if(state == PMState::Measuring) {
        BLEDevice central = BLE.central();
        BLE.poll();

        if(!central.connected()) {
            enterAdvertising();
            return;
        }

        uint32_t now = millis();
        loopPowerMeasurement();

        if (central && now - lastBleMs >= BLE_INTERVAL_MS) {
            lastBleMs = now;
            updateCyclingPowerMeasurementCharacteristic(powerFiltered, crankRevolutions, lastCrankTimestamp);
        }
    } else if(state == PMState::Idle) {
        if (wakeRequested) {
            wakeRequested = false;
            enterAdvertising();
        } else {
            delay(10);
        }
    } else {
        delay(10);
    }
}

void changeState(PMState newState) {
    Serial.print(toString(state));
    state = newState;
    Serial.print(" -> ");
    Serial.println(toString(state));
}

void enterIdle() {
    disableBLEAdvertising();
    disablePowerMeasurement();
    enableAccelAnyMotion();
    changeState(PMState::Idle);
}

void enterAdvertising() {
    enableBLEAdvertising();
    disablePowerMeasurement();
    disableAccelAnyMotion();
    changeState(PMState::Advertising);
    bleStartTime = millis();
}

void enterMeasuring() {
    enableBLEAdvertising();
    enablePowerMeasurement();
    disableAccelAnyMotion();
    changeState(PMState::Measuring);
}

