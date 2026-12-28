#include "debug_ble.h"
#include "debug_serial.h"

#if DEBUG_VIA_BLE

// ==============================================================================
// Debug BLE Service & Characteristic Constants
// ==============================================================================
static const char* const UUID_DEBUG_SERVICE        = "6E400001-b0ec-4884-8fea-f66f43393e3f";
static const char* const UUID_DEBUG_CHARACTERISTIC = "6E400002-b0ec-4884-8fea-f66f43393e3f";
static const size_t DEBUG_PAYLOAD_SIZE             = 44;
static const int DEBUG_SEND_EVERY_N_STEPS          = 4; // Send debug update every 4 steps (~40 ms at 100 Hz)

BLEService debugService(UUID_DEBUG_SERVICE);
BLECharacteristic debugCharacteristic(UUID_DEBUG_CHARACTERISTIC, BLENotify, DEBUG_PAYLOAD_SIZE);

static bool bleInitialized = false;
static int counter = 0;

void enableDebugBLEAdvertising() {
    if (!bleInitialized) {
        debugService.addCharacteristic(debugCharacteristic);
        BLE.addService(debugService);

        const uint8_t initialData[DEBUG_PAYLOAD_SIZE] = {0};
        debugCharacteristic.writeValue(initialData, DEBUG_PAYLOAD_SIZE);

        bleInitialized = true;
    }
}

void updateDebugCharacteristic(
    float omega, float accAngle, float crankAngle,
    float fLeft, float fRight, float fLeftPrev, float fLeftNext,
    float torque, float powerInstant, float powerFiltered,
    uint16_t crankRevolutions, uint16_t lastCrankTimestamp
) {
    if (!bleInitialized || !debugCharacteristic.subscribed()) {
        return;
    }
    if (counter++ % DEBUG_SEND_EVERY_N_STEPS != 0) return;

    // Exactly 44 bytes payload:
    // [0..11]   3 floats: Angles & Angular Velocity
    // [12..27]  4 floats: Forces (Left, Right, Left_Prev, Left_Next)
    // [28..39]  3 floats: Torque, Instant Power, Filtered Power
    // [40..43]  2 uint16: Revolutions, Timestamp
    uint8_t buf[DEBUG_PAYLOAD_SIZE];
    memcpy(&buf[0],  &omega, 4);
    memcpy(&buf[4],  &accAngle, 4);
    memcpy(&buf[8],  &crankAngle, 4);
    memcpy(&buf[12], &fLeft, 4);
    memcpy(&buf[16], &fRight, 4);
    memcpy(&buf[20], &fLeftPrev, 4);
    memcpy(&buf[24], &fLeftNext, 4);
    memcpy(&buf[28], &torque, 4);
    memcpy(&buf[32], &powerInstant, 4);
    memcpy(&buf[36], &powerFiltered, 4);
    memcpy(&buf[40], &crankRevolutions, 2);
    memcpy(&buf[42], &lastCrankTimestamp, 2);

    debugCharacteristic.writeValue(buf, sizeof(buf));
    DEBUG_PRINT("[BLE Debug] TX | P: ");
    DEBUG_PRINT(powerFiltered, 1);
    DEBUG_PRINT(" W | FL: ");
    DEBUG_PRINT(fLeft, 1);
    DEBUG_PRINT(" N | FR: ");
    DEBUG_PRINT(fRight, 1);
    DEBUG_PRINTLN(" N");
}

#endif
