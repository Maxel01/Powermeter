#include "state_management.h"
#include "../hal/board_config.h"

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

static unsigned long measuringStartTime = 0;

void loopState() {
    uint32_t now = millis();

    if(state == PMState::Advertising) {
        // Subtle blue flash: 40 ms pulse every 2000 ms
        uint32_t cycle = (now - bleStartTime) % 2000;
        setBoardLed(cycle < 40 ? BoardLedColor::Blue : BoardLedColor::Off);

        BLEDevice central = BLE.central();
        BLE.poll();

        if(central.connected()) {
            enterMeasuring();
        }
        if(bleStartTime > 0 && now - bleStartTime > 30000) { // timeout after 30s
            enterIdle();
        }
    } else if(state == PMState::Measuring) {
        if (!hx711Connected) {
            // Sensor error: fast red double-flash every 1000 ms (two 60ms pulses)
            uint32_t errCycle = now % 1000;
            bool redOn = (errCycle < 60) || (errCycle >= 140 && errCycle < 200);
            setBoardLed(redOn ? BoardLedColor::Red : BoardLedColor::Off);
        } else {
            // Normal operation: solid green for first 1.5s, then subtle green pulse (30 ms every 4000 ms)
            uint32_t mElapsed = now - measuringStartTime;
            if (mElapsed < 1500) {
                setBoardLed(BoardLedColor::Green);
            } else {
                uint32_t cycle = (mElapsed - 1500) % 4000;
                setBoardLed(cycle < 30 ? BoardLedColor::Green : BoardLedColor::Off);
            }
        }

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
        setBoardLed(BoardLedColor::Off);

        if (wakeRequested) {
            wakeRequested = false;
            enterAdvertising();
        } else {
            #if defined(NRF_POWER)
            NRF_POWER->TASKS_LOWPWR = 1;
            #endif
            delay(100); // Allow RTOS to enter tickless low-power sleep
        }
    } else {
        setBoardLed(BoardLedColor::Off);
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

    // Quick red flash on entering sleep
    setBoardLed(BoardLedColor::Red);
    delay(150);
    setBoardLed(BoardLedColor::Off);

    imu.enableWakeOnMotion(onMotionDetected);

    // Allow sensor lines to settle and clear any spurious transition trigger
    delay(20);
    wakeRequested = false;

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
    measuringStartTime = millis();
    changeState(PMState::Measuring);
}

