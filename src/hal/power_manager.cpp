#include "power_manager.h"
#include "board_config.h"
#include "../debug/debug_serial.h"

#include <stddef.h>
#include <pinDefinitions.h>
#include "nrf_gpio.h"
#include "nrf_power.h"

struct alignas(32) RetainedPowerState {
    uint32_t magic;
    uint32_t version;
    int32_t  zeroOffset[2];
    uint8_t  hasOffset[2];
    uint8_t  inSystemOff;
    uint8_t  reserved;
    uint32_t checksum;
};

static constexpr uint32_t RETAINED_MAGIC = 0x504D5254UL; // "PMRT"
static constexpr uint32_t RETAINED_VERSION = 1UL;
static constexpr uint8_t  GPREGRET2_SYSTEMOFF_MAGIC = 0xA5U;

__attribute__((section(".noinit"))) static RetainedPowerState s_retained;
static bool s_wokeFromSystemOff = false;
static uint32_t s_bootResetReason = 0;

static uint32_t computeChecksum(const RetainedPowerState& state) {
    const uint8_t* bytes = reinterpret_cast<const uint8_t*>(&state);
    const size_t len = offsetof(RetainedPowerState, checksum);
    uint32_t hash = 2166136261UL; // FNV-1a 32-bit offset basis
    for (size_t i = 0; i < len; ++i) {
        hash ^= bytes[i];
        hash *= 16777619UL; // FNV-1a 32-bit prime
    }
    return hash;
}

static void enableRetentionForAddress(uintptr_t addr) {
    if (addr < 0x20000000UL) {
        return;
    }
    const uint32_t offset = static_cast<uint32_t>(addr - 0x20000000UL);
    uint8_t block = 0;
    uint8_t section = 0;

    if (offset < 0x10000UL) {
        block = static_cast<uint8_t>(offset / 0x2000UL);
        section = static_cast<uint8_t>((offset % 0x2000UL) / 0x1000UL);
    } else if (offset < 0x40000UL) {
        block = 8;
        section = static_cast<uint8_t>((offset - 0x10000UL) / 0x8000UL);
    } else {
        return;
    }

    // Compute bit mask directly (Nordic SDK 15.0 nrf_power.h omits S6RETENTION_MASK)
    NRF_POWER->RAM[block].POWERSET = (1UL << (POWER_RAM_POWER_S0RETENTION_Pos + section));
}

static void configureSystemOffRamRetention() {
    // Clear ONLY the System-OFF retention bits (upper 16 bits); never touch S0POWER bits
    for (uint8_t b = 0; b <= 8; ++b) {
        NRF_POWER->RAM[b].POWERCLR = 0xFFFF0000UL;
    }

    const uintptr_t startAddr = reinterpret_cast<uintptr_t>(&s_retained);
    const uintptr_t endAddr = startAddr + sizeof(s_retained) - 1U;
    enableRetentionForAddress(startAddr);
    if (endAddr != startAddr) {
        enableRetentionForAddress(endAddr);
    }
}

void initPowerManagerEarly() {
    s_bootResetReason = nrf_power_resetreas_get();
    nrf_power_resetreas_clear(s_bootResetReason);

    const uint8_t gpreg2 = nrf_power_gpregret2_get();
    nrf_power_gpregret2_set(0);

    const bool wasValid = (s_retained.magic == RETAINED_MAGIC) &&
                          (s_retained.version == RETAINED_VERSION) &&
                          (s_retained.checksum == computeChecksum(s_retained));
    const bool prevInSystemOff = wasValid && (s_retained.inSystemOff != 0);

    if (!wasValid) {
        s_retained.magic = RETAINED_MAGIC;
        s_retained.version = RETAINED_VERSION;
        s_retained.zeroOffset[0] = 0;
        s_retained.zeroOffset[1] = 0;
        s_retained.hasOffset[0] = 0;
        s_retained.hasOffset[1] = 0;
        s_retained.inSystemOff = 0;
        s_retained.reserved = 0;
    } else {
        s_retained.inSystemOff = 0;
    }
    s_retained.checksum = computeChecksum(s_retained);

    const bool wokeByOffBit = (s_bootResetReason & POWER_RESETREAS_OFF_Msk) != 0;
    const bool wokeByMarker = prevInSystemOff || (gpreg2 == GPREGRET2_SYSTEMOFF_MAGIC);
    const bool wasPinReset  = (s_bootResetReason & POWER_RESETREAS_RESETPIN_Msk) != 0;
    s_wokeFromSystemOff = (wokeByOffBit || wokeByMarker) && !wasPinReset;

    configureSystemOffRamRetention();
}

bool didWakeFromSystemOff() {
    return s_wokeFromSystemOff;
}

uint32_t getBootResetReason() {
    return s_bootResetReason;
}

void saveRetainedZeroOffset(uint8_t channel, long offset) {
    if (channel >= 2) {
        return;
    }
    s_retained.magic = RETAINED_MAGIC;
    s_retained.version = RETAINED_VERSION;
    s_retained.zeroOffset[channel] = static_cast<int32_t>(offset);
    s_retained.hasOffset[channel] = 1;
    s_retained.checksum = computeChecksum(s_retained);
    configureSystemOffRamRetention();
}

bool getRetainedZeroOffset(uint8_t channel, long& offsetOut) {
    if (channel >= 2) {
        return false;
    }
    const bool valid = (s_retained.magic == RETAINED_MAGIC) &&
                       (s_retained.version == RETAINED_VERSION) &&
                       (s_retained.checksum == computeChecksum(s_retained));
    if (!valid || s_retained.hasOffset[channel] == 0) {
        return false;
    }
    offsetOut = static_cast<long>(s_retained.zeroOffset[channel]);
    return true;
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

    // Persist System-OFF marker and retain only the 4 KB RAM section containing s_retained
    s_retained.inSystemOff = 1;
    s_retained.checksum = computeChecksum(s_retained);
    configureSystemOffRamRetention();
    nrf_power_gpregret2_set(GPREGRET2_SYSTEMOFF_MAGIC);

    // Arm GPIO SENSE_HIGH on IMU INT1 and clear pending port latches
    nrf_gpio_cfg_sense_input(wakePin, NRF_GPIO_PIN_PULLDOWN, NRF_GPIO_PIN_SENSE_HIGH);
    NRF_P0->LATCH = 0xFFFFFFFFUL;
    NRF_P1->LATCH = 0xFFFFFFFFUL;
    NRF_GPIOTE->EVENTS_PORT = 0;
    (void)NRF_GPIOTE->EVENTS_PORT;

    nrf_power_system_off();
}
