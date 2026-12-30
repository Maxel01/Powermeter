#include "state_management.h"
#include "../hal/board_config.h"
#include "../debug/debug_serial.h"
#include "../ui/status_led.h"

#include <rtos.h>

static constexpr uint32_t WAKE_EVENT_FLAG = (1UL << 0);
static rtos::EventFlags* wakeEvents = nullptr;

static void ensureWakeEventsInitialized() {
    if (!wakeEvents) {
        static rtos::EventFlags instance;
        wakeEvents = &instance;
    }
}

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

#if DEBUG_VIA_SERIAL
uint32_t loopCounter = 0;
#endif

void loopState() {
    uint32_t now = millis();
    updateStatusLed(state, !hx711Connected, now);

    if(state == PMState::Advertising) {
        BLEDevice central = BLE.central();
        BLE.poll();

        if(central.connected()) {
            enterMeasuring();
        }
        if(bleStartTime > 0 && now - bleStartTime > 30000) { // timeout after 30s
            enterIdle();
        }
    } else if(state == PMState::Measuring) {
#if DEBUG_VIA_SERIAL
        if (loopPowerMeasurement(now)) {
            ++loopCounter;
        }
#else
        loopPowerMeasurement(now);
#endif

        if (now - lastBleMs >= BLE_INTERVAL_MS) {
            BLEDevice central = BLE.central();
            BLE.poll();

            if(!central.connected()) {
                enterAdvertising();
                return;
            }

            pollZeroCalibration(now);

            lastBleMs = now;
            int16_t blePowerW = (int16_t)constrain((long)roundf(powerFiltered), 0L, 32767L);
            updateCyclingPowerMeasurementCharacteristic(blePowerW, crankRevolutions, lastCrankTimestamp, pedalBalanceAvailable, pedalBalancePercent);

            static unsigned long lastBatteryMs = 0;
            if (now - lastBatteryMs >= BATTERY_INTERVAL_MS) {
                lastBatteryMs = now;
                updateBatteryLevel(getBatteryLevel());
            }

#if DEBUG_VIA_SERIAL
            DEBUG_PRINT("[BLE] CPS sent | Loop: ");
            DEBUG_PRINT(loopCounter * (1000UL / BLE_INTERVAL_MS));
            DEBUG_PRINT(" Hz | Power: ");
            DEBUG_PRINT(blePowerW);
            DEBUG_PRINT(" W | Rev: ");
            DEBUG_PRINTLN(crankRevolutions);
            loopCounter = 0;
#endif
        }
    } else if(state == PMState::Idle) {
        if(!wakeRequested) {
            ensureWakeEventsInitialized();
            // Block indefinitely until the motion ISR sets WAKE_EVENT_FLAG.
            // Allows Mbed OS idle thread to enter tickless System-ON sleep
            // and resume right here without resetting the MCU.
            wakeEvents->wait_any(WAKE_EVENT_FLAG, osWaitForever, true);
        }

        if(wakeRequested) {
            wakeRequested = false;
            if(wakeEvents) {
                wakeEvents->clear(WAKE_EVENT_FLAG);
            }
            DEBUG_PRINTLN("Motion detected - waking up!");
            enterAdvertising();
        }
    } else {
        delay(10);
    }
}

static void onMotionDetected() {
    if (state == PMState::Idle) {
        wakeRequested = true;
        if (wakeEvents) {
            wakeEvents->set(WAKE_EVENT_FLAG);
        }
    }
}

void changeState(PMState newState) {
    DEBUG_PRINT(toString(state));
    state = newState;
    DEBUG_PRINT(" -> ");
    DEBUG_PRINTLN(toString(state));
    notifyStatusLedStateChange(newState);
}

void enterIdle() {
    disableBLEAdvertising();
    disablePowerMeasurement();

    ensureWakeEventsInitialized();
    imu.enableWakeOnMotion(onMotionDetected);
    changeState(PMState::Idle);

    // Clear any spurious interrupt triggered during reconfiguration or the sleep delay
    wakeRequested = false;
    wakeEvents->clear(WAKE_EVENT_FLAG);
}

void enterAdvertising() {
    enableBLEAdvertising();
    disablePowerMeasurement();
    imu.disableWakeOnMotion();
    changeState(PMState::Advertising);
    bleStartTime = millis();
}

void enterMeasuring() {
    imu.disableWakeOnMotion();
    enablePowerMeasurement();
    changeState(PMState::Measuring);
}

