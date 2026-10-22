#include "status_led.h"
#include "../hal/board_config.h"

static unsigned long stateEnteredMs = 0;

void initStatusLed() {
    setBoardLed(BoardLedColor::Off);
}

void notifyStatusLedStateChange(PMState newState) {
    stateEnteredMs = millis();

    if (newState == PMState::Idle) {
        // Quick red flash on entering sleep
        setBoardLed(BoardLedColor::Red);
        delay(150);
        setBoardLed(BoardLedColor::Off);
    }
}

void updateStatusLed(PMState state, bool sensorError, uint32_t now) {
    switch (state) {
        case PMState::Advertising: {
            // Subtle blue flash: 40 ms pulse every 2000 ms
            uint32_t cycle = (now - stateEnteredMs) % 2000;
            setBoardLed(cycle < 40 ? BoardLedColor::Blue : BoardLedColor::Off);
            break;
        }

        case PMState::Measuring: {
            if (sensorError) {
                // Sensor error: fast red double-flash every 1000 ms (two 60ms pulses)
                uint32_t errCycle = now % 1000;
                bool redOn = (errCycle < 60) || (errCycle >= 140 && errCycle < 200);
                setBoardLed(redOn ? BoardLedColor::Red : BoardLedColor::Off);
            } else {
                // Normal operation: solid green for first 1.5s, then subtle green pulse (30 ms every 4000 ms)
                uint32_t mElapsed = now - stateEnteredMs;
                if (mElapsed < 1500) {
                    setBoardLed(BoardLedColor::Green);
                } else {
                    uint32_t cycle = (mElapsed - 1500) % 4000;
                    setBoardLed(cycle < 30 ? BoardLedColor::Green : BoardLedColor::Off);
                }
            }
            break;
        }

        case PMState::Idle:
        default:
            setBoardLed(BoardLedColor::Off);
            break;
    }
}
