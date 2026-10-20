#include "ble_communication.h"
#include "ble_debug_communication.h"

// BLE Service/Characteristics
BLEService cyclingPowerService("1818"); // Cycling Power Service
BLECharacteristic cyclingPowerFeatureCharacteristic("2A65", BLERead, 4);
BLECharacteristic cyclingPowerMeasurementCharacteristic("2A63", BLENotify, 8);
BLECharacteristic sensorLocationCharacteristic("2A5D", BLERead, 1); 

BLEService batteryService("180F"); // Battery Service
BLEUnsignedCharCharacteristic batteryLevelCharacteristic("2A19", BLERead | BLENotify); // Battery Level 0-100%

const uint16_t cyclingPowerMeasurementFlags = (1 << 5); // Crank Revolution Data Present (bit 5) 0x0020
static bool bleInitialized = false;

void enableBLEAdvertising() {
    if (!bleInitialized) {
        int status = BLE.begin();
        if (!status) {
            Serial.print("Failed to start BLE: ");
            Serial.println(status);
            while (1) delay(1000);
        }

        BLE.setLocalName("BikePowermeter-Test");
        BLE.setDeviceName("BikePowermeter-Test");
        BLE.setAdvertisedService(cyclingPowerService);

        cyclingPowerService.addCharacteristic(cyclingPowerFeatureCharacteristic);
        cyclingPowerService.addCharacteristic(cyclingPowerMeasurementCharacteristic);
        cyclingPowerService.addCharacteristic(sensorLocationCharacteristic);
        BLE.addService(cyclingPowerService);

        batteryService.addCharacteristic(batteryLevelCharacteristic);
        BLE.addService(batteryService);

        const uint8_t features[4] = {0x00, 0x00, 0x00, 0x00};
        cyclingPowerFeatureCharacteristic.writeValue(features, 4); // no special features
        sensorLocationCharacteristic.writeValue((uint8_t) 5); // left crank
        batteryLevelCharacteristic.writeValue((uint8_t) 100);

        enableDebugBLEAdvertising();

        bleInitialized = true;
    }

    BLE.advertise();
    Serial.println("Advertising as BikePowermeter-Test");
}

void updateCyclingPowerMeasurementCharacteristic(int16_t power, uint16_t crankRevolutions, uint16_t lastCrankTimestamp) {
    uint8_t buf[8];
    memcpy(&buf[0], &cyclingPowerMeasurementFlags, 2);
    memcpy(&buf[2], &power, 2);
    memcpy(&buf[4], &crankRevolutions, 2);
    memcpy(&buf[6], &lastCrankTimestamp, 2);

    cyclingPowerMeasurementCharacteristic.writeValue(buf, 8);
}

void updateBatteryLevel(uint8_t batteryLevel) {
    batteryLevelCharacteristic.writeValue(batteryLevel);
}

void disableBLEAdvertising() {
    BLE.stopAdvertise();
    BLE.disconnect();
    //BLE.end(); TODO
    Serial.println("BLE advertising stopped.");
}