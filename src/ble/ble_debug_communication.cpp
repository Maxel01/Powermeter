#include "BLEProperty.h"
#include "ble_debug_communication.h"

// BLE Service/Characteristics
BLEService debugService("6E400001-b0ec-4884-8fea-f66f43393e3f"); // Debug Service
BLECharacteristic debugCharacteristic("6E400002-b0ec-4884-8fea-f66f43393e3f", BLENotify, 44);

static bool bleInitialized = false;

void enableDebugBLEAdvertising() {
    if (!DEBUG_VIA_BLE) {
        return;
    }
    if (!bleInitialized) {
        debugService.addCharacteristic(debugCharacteristic);
        BLE.addService(debugService);

        const uint8_t debugData[44] = {
            0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
            0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
            0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
            0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
            0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
            0x00, 0x00, 0x00, 0x00
        };
        debugCharacteristic.writeValue(debugData, 44);

        bleInitialized = true;
    }
}

static int counter = 0;
static const int SEND_EVERY_N = 4; // send debug update every 4 steps (~40 ms at 100 Hz)

void updateDebugCharacteristic(float omega, float accAngle, float crankAngle, float F_prev, float F_next,
                               uint16_t crankRevolutions, uint16_t lastCrankTimestamp, float F, float torque,
                               float powerInstant, float powerFiltered) {
    if (!DEBUG_VIA_BLE || !bleInitialized) {
        return;
    }
    if (counter++ % SEND_EVERY_N != 0) return;
    uint8_t buf[44];
    memcpy(&buf[0], &omega, sizeof(omega));                             // float    -> 4 bytes
    memcpy(&buf[4], &accAngle, sizeof(accAngle));                       // float    -> 4 bytes
    memcpy(&buf[8], &crankAngle, sizeof(crankAngle));                   // float    -> 4 bytes
    memcpy(&buf[12], &F_prev, sizeof(F_prev));                          // float    -> 4 bytes
    memcpy(&buf[16], &F_next, sizeof(F_next));                          // float    -> 4 bytes
    memcpy(&buf[20], &crankRevolutions, sizeof(crankRevolutions));      // uint16_t -> 2 bytes
    memcpy(&buf[22], &lastCrankTimestamp, sizeof(lastCrankTimestamp));  // uint16_t -> 2 bytes
    memcpy(&buf[24], &F, sizeof(F));                                    // float    -> 4 bytes
    memcpy(&buf[28], &torque, sizeof(torque));                          // float    -> 4 bytes
    memcpy(&buf[32], &powerInstant, sizeof(powerInstant));              // float    -> 4 bytes
    memcpy(&buf[36], &powerFiltered, sizeof(powerFiltered));            // float    -> 4 bytes
    memset(&buf[40], 0, 4);                                             // reserved / padding

    /*Serial.print("Updating debug characteristic with values: ");
    Serial.print("omega: "); Serial.print(omega / PI * 180); Serial.print(", ");
    Serial.print("accAngle: "); Serial.print(accAngle / PI * 180); Serial.print(", ");
    Serial.print("crankAngle: "); Serial.print(crankAngle / PI * 180); Serial.print(", ");
    Serial.println("");*/
    /*Serial.print(omega / PI * 180);
    Serial.print(",");
    Serial.print(accAngle / PI * 180);
    Serial.print(",");
    Serial.println(crankAngle / PI * 180);*/

    debugCharacteristic.writeValue(buf, 44);
}