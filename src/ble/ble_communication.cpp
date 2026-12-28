#include "ble_communication.h"
#include "ble_debug_communication.h"
#include "../hal/debug_serial.h"

// BLE Service & Characteristics
BLEService cyclingPowerService("1818"); // Cycling Power Service
BLECharacteristic cyclingPowerFeatureCharacteristic("2A65", BLERead, 4);
BLECharacteristic cyclingPowerMeasurementCharacteristic("2A63", BLENotify, 9); // Max 9 bytes (with balance)
BLECharacteristic sensorLocationCharacteristic("2A5D", BLERead, 1);

BLEService batteryService("180F"); // Battery Service
BLEUnsignedCharCharacteristic batteryLevelCharacteristic("2A19", BLERead | BLENotify);

static bool bleInitialized = false;

void enableBLEAdvertising() {
    if (!bleInitialized) {
        int status = BLE.begin();
        if (!status) {
            DEBUG_PRINT("Failed to start BLE: ");
            DEBUG_PRINTLN(status);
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

        // Default feature set: Crank Revolution Data supported
        uint32_t defaultFeatures = BleCpsFeature::CrankRevolutionDataSupported;
        uint8_t featureBytes[4];
        memcpy(featureBytes, &defaultFeatures, sizeof(featureBytes));
        cyclingPowerFeatureCharacteristic.writeValue(featureBytes, sizeof(featureBytes));

        sensorLocationCharacteristic.writeValue((uint8_t)SensorLocation::LeftCrank);
        batteryLevelCharacteristic.writeValue((uint8_t)100);

        enableDebugBLEAdvertising();

        bleInitialized = true;
    }

    BLE.advertise();
    DEBUG_PRINTLN("Advertising as BikePowermeter-Test");
}

void updateBleSensorFeatures(bool dualSided, bool leftConnected, bool rightConnected) {
    if (!bleInitialized) return;

    uint32_t featureMask = BleCpsFeature::CrankRevolutionDataSupported;
    SensorLocation location = SensorLocation::Other;

    if (dualSided) {
        featureMask |= BleCpsFeature::PedalPowerBalanceSupported;
        location = SensorLocation::CrankSpider;
    } else if (leftConnected) {
        location = SensorLocation::LeftCrank;
    } else if (rightConnected) {
        location = SensorLocation::RightCrank;
    }

    uint8_t featureBytes[4];
    memcpy(featureBytes, &featureMask, sizeof(featureBytes));
    cyclingPowerFeatureCharacteristic.writeValue(featureBytes, sizeof(featureBytes));
    sensorLocationCharacteristic.writeValue((uint8_t)location);
}

void updateCyclingPowerMeasurementCharacteristic(int16_t power, uint16_t crankRevolutions, uint16_t lastCrankTimestamp, bool hasBalance, uint8_t pedalBalancePercent) {
    uint16_t flags = BleCpsMeasurementFlags::CrankRevolutionDataPresent;

    if (hasBalance) {
        flags |= BleCpsMeasurementFlags::PedalPowerBalancePresent;
        // Bit 1 = 0: Pedal Power Balance Reference: 0 = Left pedal
        uint8_t buf[9];
        memcpy(&buf[0], &flags, 2);
        memcpy(&buf[2], &power, 2);
        // Bluetooth SIG spec: resolution is 0.5% (e.g. 50.0% -> 100)
        buf[4] = (uint8_t)(pedalBalancePercent * 2);
        memcpy(&buf[5], &crankRevolutions, 2);
        memcpy(&buf[7], &lastCrankTimestamp, 2);
        cyclingPowerMeasurementCharacteristic.writeValue(buf, sizeof(buf));
    } else {
        uint8_t buf[8];
        memcpy(&buf[0], &flags, 2);
        memcpy(&buf[2], &power, 2);
        memcpy(&buf[4], &crankRevolutions, 2);
        memcpy(&buf[6], &lastCrankTimestamp, 2);
        cyclingPowerMeasurementCharacteristic.writeValue(buf, sizeof(buf));
    }
}

void updateBatteryLevel(uint8_t batteryLevel) {
    batteryLevelCharacteristic.writeValue(batteryLevel);
}

void disableBLEAdvertising() {
    BLE.stopAdvertise();
    BLE.disconnect();
    DEBUG_PRINTLN("BLE advertising stopped.");
}