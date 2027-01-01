#include "status_led.h"
#include "../core/state_management.h"
#include "../hal/board_config.h"

static unsigned long stateEnteredMs = 0;

void notifyStatusLedStateChange(PMState newState) {
    stateEnteredMs = millis();
    if (newState == PMState::Sleep) {
        setBoardLed(BoardLedColor::Red);
        delay(200);
        setBoardLed(BoardLedColor::Off);
    }
}

void updateStatusLed(PMState state, LedStatusCode statusCode, uint32_t now) {
    switch (state) {
        case PMState::Advertising: {
            // Subtle blue flash: 40 ms pulse every 2000 ms
            uint32_t cycle = (now - stateEnteredMs) % 2000;
            setBoardLed(cycle < 40 ? BoardLedColor::Blue : BoardLedColor::Off);
            break;
        }

        case PMState::Measuring: {
            switch (statusCode) {
                case LedStatusCode::NoSensor: {
                    // 2x Red every 1500 ms
                    uint32_t cycle = now % 1500;
                    bool on = (cycle < 60) || (cycle >= 140 && cycle < 200);
                    setBoardLed(on ? BoardLedColor::Red : BoardLedColor::Off);
                    break;
                }

                case LedStatusCode::MissingConfig: {
                    // 3x Red every 1500 ms
                    uint32_t cycle = now % 1500;
                    bool on = (cycle < 60) || (cycle >= 140 && cycle < 200) || (cycle >= 280 && cycle < 340);
                    setBoardLed(on ? BoardLedColor::Red : BoardLedColor::Off);
                    break;
                }

                case LedStatusCode::NeedsZeroOffset: {
                    // 1x Yellow every 1500 ms
                    uint32_t cycle = now % 1500;
                    setBoardLed(cycle < 100 ? BoardLedColor::Yellow : BoardLedColor::Off);
                    break;
                }

                case LedStatusCode::PartialCalibration: {
                    // 2x Yellow every 2000 ms
                    uint32_t cycle = now % 2000;
                    bool on = (cycle < 80) || (cycle >= 180 && cycle < 260);
                    setBoardLed(on ? BoardLedColor::Yellow : BoardLedColor::Off);
                    break;
                }

                case LedStatusCode::Ok:
                default: {
                    // Normal operation: solid green for first 1.5s, then subtle green pulse (30 ms every 4000 ms)
                    uint32_t mElapsed = now - stateEnteredMs;
                    if (mElapsed < 1500) {
                        setBoardLed(BoardLedColor::Green);
                    } else {
                        uint32_t cycle = (mElapsed - 1500) % 4000;
                        setBoardLed(cycle < 30 ? BoardLedColor::Green : BoardLedColor::Off);
                    }
                    break;
                }
            }
            break;
        }

        case PMState::Sleep:
        default:
            setBoardLed(BoardLedColor::Off);
            break;
    }
}
