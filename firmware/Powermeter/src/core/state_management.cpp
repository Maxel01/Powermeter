#include "state_management.h"
#include "../calibration/calibration.h"
#include "../ble/config_ble.h"
#include "../hal/board_config.h"
#include "../hal/power_manager.h"
#include "../debug/debug_serial.h"
#include "../ui/status_led.h"

PMState state = PMState::NotSet;
unsigned long bleStartTime = 0;

unsigned long lastBleMs = 0;

const char* toString(PMState s) {
    switch (s) {
        case PMState::NotSet:       return "NotSet";
        case PMState::Sleep:        return "Sleep";
        case PMState::Advertising:  return "Advertising";
        case PMState::Measuring:    return "Measuring";
        default:                    return "Unknown";
    }
}

#if DEBUG_VIA_SERIAL
uint32_t loopCounter = 0;
uint32_t sleepSumMs = 0;
#endif

void loopState() {
    uint32_t now = millis();
    updateStatusLed(state, getLedStatusCode(), now);

    if(state == PMState::Advertising) {
        BLEDevice central = BLE.central();
        BLE.poll();

        if(central.connected()) {
            enterMeasuring();
        }
        if(bleStartTime > 0 && now - bleStartTime > 30000) { // timeout after 30s
            enterSleep();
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
            pollConfigBle();

            lastBleMs = millis();
            int16_t blePowerW = (int16_t)constrain((long)roundf(powerFiltered), 0L, 32767L);
            updateCyclingPowerMeasurementCharacteristic(blePowerW, crankRevolutions, lastCrankTimestamp, pedalBalanceAvailable, pedalBalanceHalfPercent, needsOffsetCompensation);
            updateConfigStatusBle();
            updateScaleCalBle();

            static unsigned long lastBatteryMs = 0;
            if (now - lastBatteryMs >= BATTERY_INTERVAL_MS) {
                lastBatteryMs = now;
                updateBatteryLevel(getBatteryLevel());
            }

#if DEBUG_VIA_SERIAL
            DEBUG_PRINT("[BLE] CPS sent | Loop: ");
            DEBUG_PRINT(loopCounter * (1000UL / BLE_INTERVAL_MS));
            DEBUG_PRINT(" Hz | Sleep: ");
            if (loopCounter > 0) {
                DEBUG_PRINT(static_cast<float>(sleepSumMs) / static_cast<float>(loopCounter), 1);
            } else {
                DEBUG_PRINT(0.0f, 1);
            }
            DEBUG_PRINT(" ms (");
            DEBUG_PRINT(sleepSumMs);
            DEBUG_PRINT("/");
            DEBUG_PRINT(BLE_INTERVAL_MS);
            DEBUG_PRINT(" ms) | Power: ");
            DEBUG_PRINT(blePowerW);
            DEBUG_PRINT(" W | Rev: ");
            DEBUG_PRINTLN(crankRevolutions);
            loopCounter = 0;
            sleepSumMs = 0;
#endif
        }

        const uint32_t afterMs = millis();
        uint32_t sleepMs = getNextMeasurementDelayMs(afterMs);
        const uint32_t bleElapsed = afterMs - lastBleMs;
        const uint32_t bleRemaining = (bleElapsed >= BLE_INTERVAL_MS) ? 0 : (BLE_INTERVAL_MS - bleElapsed);
        if (bleRemaining < sleepMs) {
            sleepMs = bleRemaining;
        }
        // Leave 1 ms margin for RTOS tick quantization so the 100 Hz tick never oversleeps
        if (sleepMs > 1) {
            const uint32_t d = sleepMs - 1;
#if DEBUG_VIA_SERIAL
            sleepSumMs += d;
#endif
            delay(d);
        }
    } else {
        delay(10);
    }
}

void changeState(PMState newState) {
    DEBUG_PRINT(toString(state));
    state = newState;
    DEBUG_PRINT(" -> ");
    DEBUG_PRINTLN(toString(state));
    notifyStatusLedStateChange(newState);
}

void enterSleep() {
    disableBLEAdvertising();
    if (hasPendingCalibrationSave()) {
        delay(50);
        commitCalibrationConfigToFlash();
    }
    disablePowerMeasurement();

    imu.enableWakeOnMotion();
    if (!waitForWakePinIdle(imu)) {
        DEBUG_PRINTLN("Motion active during sleep entry - resuming Advertising!");
        enterAdvertising();
        return;
    }

    changeState(PMState::Sleep);
    enterSystemOff();
}

void enterAdvertising() {
    if (hasPendingCalibrationSave()) {
        BLE.stopAdvertise();
        delay(50);
        commitCalibrationConfigToFlash();
    }
    enableBLEAdvertising();
    disablePowerMeasurement();
    imu.disableWakeOnMotion();
    changeState(PMState::Advertising);
    bleStartTime = millis();
}

void enterMeasuring() {
    imu.disableWakeOnMotion();
    enablePowerMeasurement();
    syncConfigBleCharacteristic();
    updateConfigStatusBle(true);
    updateScaleCalBle(true);
    lastBleMs = millis();
#if DEBUG_VIA_SERIAL
    loopCounter = 0;
    sleepSumMs = 0;
#endif
    changeState(PMState::Measuring);
}

