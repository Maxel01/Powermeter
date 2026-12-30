#include "power_manager.h"
#include "board_config.h"
#include "../debug/debug_serial.h"

#include <pinDefinitions.h>
#include "nrf_gpio.h"
#include "nrf_power.h"

static constexpr uint8_t GPREGRET2_SYSTEMOFF_MAGIC = 0xA5U;

static bool s_wokeFromSystemOff = false;
static uint32_t s_bootResetReason = 0;

void initPowerManagerEarly() {
    s_bootResetReason = nrf_power_resetreas_get();
    nrf_power_resetreas_clear(s_bootResetReason);

    const uint8_t gpreg2 = nrf_power_gpregret2_get();
    nrf_power_gpregret2_set(0);

    const bool wokeByOffBit = (s_bootResetReason & POWER_RESETREAS_OFF_Msk) != 0;
    const bool wokeByMarker = (gpreg2 == GPREGRET2_SYSTEMOFF_MAGIC);
    const bool wasPinReset  = (s_bootResetReason & POWER_RESETREAS_RESETPIN_Msk) != 0;
    s_wokeFromSystemOff = (wokeByOffBit || wokeByMarker) && !wasPinReset;
}

bool didWakeFromSystemOff() {
    return s_wokeFromSystemOff;
}

uint32_t getBootResetReason() {
    return s_bootResetReason;
}

void disconnectGpioPin(uint8_t arduinoPin) {
    const PinName pn = digitalPinToPinName(arduinoPin);
    if (pn != NC) {
        nrf_gpio_cfg_default(static_cast<uint32_t>(pn));
    }
}

bool waitForWakePinIdle(IImuSensor& imu, uint32_t timeoutMs) {
    const uint32_t wakePin = getBoardWakePin();

    // Ensure INT1 stays stably LOW before arming level-triggered SENSE_HIGH wake-up
    nrf_gpio_cfg_input(wakePin, NRF_GPIO_PIN_PULLDOWN);
    const uint32_t startMs = millis();
    int stableLowCount = 0;
    while (stableLowCount < 4) {
        if (nrf_gpio_pin_read(wakePin) == 0) {
            ++stableLowCount;
        } else {
            stableLowCount = 0;
            imu.clearWakeInterrupt();
            if (millis() - startMs >= timeoutMs) {
                nrf_gpio_cfg_default(wakePin);
                return false;
            }
        }
        delay(5);
    }
    return true;
}

void enterSystemOff() {
    const uint32_t wakePin = getBoardWakePin();

    setBoardLed(BoardLedColor::Off);
    prepareBoardForSystemOff();

#if DEBUG_VIA_SERIAL
    DEBUG_PRINTLN("Entering NRF_POWER->SYSTEMOFF...");
    Serial.flush();
#endif

    // Clear all GPIOTE channels so no IN_EVENT remains active
    NRF_GPIOTE->INTENCLR = 0xFFFFFFFFUL;
    for (int i = 0; i < 8; ++i) {
        NRF_GPIOTE->CONFIG[i] = 0;
    }

    nrf_power_gpregret2_set(GPREGRET2_SYSTEMOFF_MAGIC);

    // Arm GPIO SENSE_HIGH on IMU INT1 and clear pending port latches
    nrf_gpio_cfg_sense_input(wakePin, NRF_GPIO_PIN_PULLDOWN, NRF_GPIO_PIN_SENSE_HIGH);
    NRF_P0->LATCH = 0xFFFFFFFFUL;
    NRF_P1->LATCH = 0xFFFFFFFFUL;
    NRF_GPIOTE->EVENTS_PORT = 0;
    (void)NRF_GPIOTE->EVENTS_PORT;

    nrf_power_system_off();
}
