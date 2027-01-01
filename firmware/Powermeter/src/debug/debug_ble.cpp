#include "debug_ble.h"
#include "debug_serial.h"

#if DEBUG_VIA_BLE

// ==============================================================================
// Debug BLE Service & Characteristic Constants
// ==============================================================================
static const char* const UUID_DEBUG_SERVICE            = "6E400001-b0ec-4884-8fea-f66f43393e3f";
static const char* const UUID_DEBUG_CHARACTERISTIC     = "6E400002-b0ec-4884-8fea-f66f43393e3f";
static const char* const UUID_DEBUG_RAW_CHARACTERISTIC = "6E400003-b0ec-4884-8fea-f66f43393e3f";
static constexpr int DEBUG_LOOP_HZ = 100;
static constexpr size_t DEBUG_SAMPLE_SIZE = 48;
static constexpr size_t DEBUG_BATCH_SIZE = DEBUG_BLE_BATCH_SIZE;
static constexpr size_t DEBUG_PACKET_SIZE = DEBUG_SAMPLE_SIZE * DEBUG_BATCH_SIZE;
static constexpr size_t DEBUG_RAW_SAMPLE_SIZE = 20;
static constexpr size_t DEBUG_RAW_BATCH_SIZE  = 10;
static constexpr size_t DEBUG_RAW_PACKET_SIZE = DEBUG_RAW_SAMPLE_SIZE * DEBUG_RAW_BATCH_SIZE;
static constexpr int DEBUG_MIN_STEPS_BY_RATE =
    (DEBUG_LOOP_HZ + DEBUG_BLE_MAX_NOTIFY_HZ - 1) / DEBUG_BLE_MAX_NOTIFY_HZ;
static constexpr int DEBUG_STEPS_PER_NOTIFY =
    (static_cast<int>(DEBUG_BATCH_SIZE) > DEBUG_MIN_STEPS_BY_RATE)
        ? static_cast<int>(DEBUG_BATCH_SIZE)
        : DEBUG_MIN_STEPS_BY_RATE;
static constexpr int DEBUG_CAPTURE_START_STEP =
    DEBUG_STEPS_PER_NOTIFY - static_cast<int>(DEBUG_BATCH_SIZE);

static_assert(DEBUG_BLE_BATCH_SIZE >= 1 && DEBUG_BLE_BATCH_SIZE <= 4,
              "DEBUG_BLE_BATCH_SIZE must be between 1 and 4 (4 * 48 B = 192 B fits within nRF52840 BLE ATT MTU)");
static_assert(DEBUG_BLE_MAX_NOTIFY_HZ >= 1 && DEBUG_BLE_MAX_NOTIFY_HZ <= DEBUG_LOOP_HZ,
              "DEBUG_BLE_MAX_NOTIFY_HZ must be between 1 and 100 Hz");
static_assert(DEBUG_RAW_PACKET_SIZE <= 240,
              "DEBUG_RAW_PACKET_SIZE must fit within nRF52840 BLE ATT MTU");

BLEService debugService(UUID_DEBUG_SERVICE);
BLECharacteristic debugCharacteristic(UUID_DEBUG_CHARACTERISTIC, BLENotify, DEBUG_PACKET_SIZE);
BLECharacteristic debugRawCharacteristic(UUID_DEBUG_RAW_CHARACTERISTIC, BLENotify, DEBUG_RAW_PACKET_SIZE);

static bool bleInitialized = false;
static uint8_t batchBuf[DEBUG_PACKET_SIZE];
static int stepInCycle = 0;
static size_t batchCount = 0;
static uint8_t rawBatchBuf[DEBUG_RAW_PACKET_SIZE];
static size_t rawBatchCount = 0;

void enableDebugBLEAdvertising() {
    if (!bleInitialized) {
        debugService.addCharacteristic(debugCharacteristic);
        debugService.addCharacteristic(debugRawCharacteristic);
        BLE.addService(debugService);

        const uint8_t initialData[DEBUG_PACKET_SIZE] = {0};
        debugCharacteristic.writeValue(initialData, DEBUG_PACKET_SIZE);
        const uint8_t initialRawData[DEBUG_RAW_PACKET_SIZE] = {0};
        debugRawCharacteristic.writeValue(initialRawData, DEBUG_RAW_PACKET_SIZE);

        bleInitialized = true;
    }
}

void updateDebugCharacteristic(
    float omega, float accAngle, float crankAngle,
    float fLeft, float fRight, float fLeftPrev, float fLeftNext,
    float torque, float powerInstant, float powerFiltered,
    uint16_t crankRevolutions, uint16_t lastCrankTimestamp,
    uint32_t timestampMs
) {
    if (!bleInitialized || !debugCharacteristic.subscribed()) {
        stepInCycle = 0;
        batchCount = 0;
        return;
    }

    const int currentStep = stepInCycle++;
    if (currentStep >= DEBUG_CAPTURE_START_STEP && batchCount < DEBUG_BATCH_SIZE) {
        // Exactly 48 bytes per sample:
        // [0..11]   3 floats: Angles & Angular Velocity
        // [12..27]  4 floats: Forces (Left, Right, Left_Prev, Left_Next)
        // [28..39]  3 floats: Torque, Instant Power, Filtered Power
        // [40..43]  2 uint16: Revolutions, Timestamp
        // [44..47]  1 uint32: MCU timestamp [ms]
        uint8_t* dst = &batchBuf[batchCount * DEBUG_SAMPLE_SIZE];
        memcpy(&dst[0],  &omega, 4);
        memcpy(&dst[4],  &accAngle, 4);
        memcpy(&dst[8],  &crankAngle, 4);
        memcpy(&dst[12], &fLeft, 4);
        memcpy(&dst[16], &fRight, 4);
        memcpy(&dst[20], &fLeftPrev, 4);
        memcpy(&dst[24], &fLeftNext, 4);
        memcpy(&dst[28], &torque, 4);
        memcpy(&dst[32], &powerInstant, 4);
        memcpy(&dst[36], &powerFiltered, 4);
        memcpy(&dst[40], &crankRevolutions, 2);
        memcpy(&dst[42], &lastCrankTimestamp, 2);
        memcpy(&dst[44], &timestampMs, 4);
        batchCount++;
    }

    if (stepInCycle >= DEBUG_STEPS_PER_NOTIFY) {
        debugCharacteristic.writeValue(batchBuf, batchCount * DEBUG_SAMPLE_SIZE);
        DEBUG_PRINT("[BLE Debug] TX (");
        DEBUG_PRINT(batchCount);
        DEBUG_PRINT("x) | P: ");
        DEBUG_PRINT(powerFiltered, 1);
        DEBUG_PRINT(" W | FL: ");
        DEBUG_PRINT(fLeft, 1);
        DEBUG_PRINT(" N | FR: ");
        DEBUG_PRINT(fRight, 1);
        DEBUG_PRINTLN(" N");
        stepInCycle = 0;
        batchCount = 0;
    }
}

void updateDebugRawCharacteristic(
    bool captureSample,
    bool flushNow,
    bool leftUpdated, long rawLeft,
    bool rightUpdated, long rawRight,
    float omega,
    uint32_t timestampMs
) {
    if (!bleInitialized || !debugRawCharacteristic.subscribed()) {
        rawBatchCount = 0;
        return;
    }

    if (!captureSample) {
        if (flushNow && rawBatchCount > 0) {
            debugRawCharacteristic.writeValue(rawBatchBuf, rawBatchCount * DEBUG_RAW_SAMPLE_SIZE);
        }
        rawBatchCount = 0;
        return;
    }

    if (leftUpdated || rightUpdated) {
        uint8_t* dst = &rawBatchBuf[rawBatchCount * DEBUG_RAW_SAMPLE_SIZE];
        const int32_t rL   = static_cast<int32_t>(rawLeft);
        const int32_t rR   = static_cast<int32_t>(rawRight);
        const uint8_t mask = (leftUpdated ? 0x01U : 0x00U) | (rightUpdated ? 0x02U : 0x00U);

        memset(dst, 0, DEBUG_RAW_SAMPLE_SIZE);
        memcpy(&dst[0],  &rL,          4);
        memcpy(&dst[4],  &rR,          4);
        memcpy(&dst[8],  &omega,       4);
        memcpy(&dst[12], &timestampMs, 4);
        dst[16] = mask;
        rawBatchCount++;
    }

    if (rawBatchCount >= DEBUG_RAW_BATCH_SIZE || (flushNow && rawBatchCount > 0)) {
        debugRawCharacteristic.writeValue(rawBatchBuf, rawBatchCount * DEBUG_RAW_SAMPLE_SIZE);
        rawBatchCount = 0;
    }
}

#endif
