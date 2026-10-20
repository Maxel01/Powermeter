#include "state_management.h"
#include "src/hal/board_config.h"

PMState state = PMState::NotSet;
volatile bool wakeRequested = false;
unsigned long bleStartTime = 0;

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

volatile uint32_t loopCounter = 0;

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

        uint32_t now = millis();
        if(loopPowerMeasurement(now))
            ++loopCounter;

        if (now - lastBleMs >= BLE_INTERVAL_MS) {
            BLEDevice central = BLE.central();
            BLE.poll();

            if(!central.connected()) {
                enterAdvertising();
                return;
            }

            lastBleMs = now;
            updateCyclingPowerMeasurementCharacteristic(powerFiltered, crankRevolutions, lastCrankTimestamp);

            static unsigned long lastBatteryMs = 0;
            if (now - lastBatteryMs >= BATTERY_INTERVAL_MS) {
                lastBatteryMs = now;
                updateBatteryLevel(getBatteryLevel());
            }

            Serial.println("BLE");
            Serial.println(loopCounter * 4);  // print outside the fast measurement loop
            loopCounter = 0;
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

static void onMotionDetected() {
    if (state == PMState::Idle) {
        Serial.println("Motion detected - waking up!");
        wakeRequested = true;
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
    imu.enableWakeOnMotion(onMotionDetected);
    changeState(PMState::Idle);
}

void enterAdvertising() {
    enableBLEAdvertising();
    disablePowerMeasurement();
    imu.disableWakeOnMotion();
    changeState(PMState::Advertising);
    bleStartTime = millis();
}

void enterMeasuring() {
    enableBLEAdvertising();
    enablePowerMeasurement();
    imu.disableWakeOnMotion();
    changeState(PMState::Measuring);
}

