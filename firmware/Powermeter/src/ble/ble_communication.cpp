#include "ble_communication.h"
#include "config_ble.h"
#include "../debug/debug_ble.h"
#include "../debug/debug_serial.h"

// BLE Service & Characteristics
BLEService cyclingPowerService("1818"); // Cycling Power Service
BLECharacteristic cyclingPowerFeatureCharacteristic("2A65", BLERead, 4);
BLECharacteristic cyclingPowerMeasurementCharacteristic("2A63", BLENotify, 9); // Max 9 bytes (with balance)
BLECharacteristic cyclingPowerControlPointCharacteristic("2A66", BLEWrite | BLEIndicate, 20);
BLECharacteristic sensorLocationCharacteristic("2A5D", BLERead, 1);

BLEService batteryService("180F"); // Battery Service
BLEUnsignedCharCharacteristic batteryLevelCharacteristic("2A19", BLERead | BLENotify);

static bool bleInitialized     = false;
static bool bleFeaturesSynced  = false;
static bool lastBleDualSided   = false;
static bool lastBleLeftActive  = false;
static bool lastBleRightActive = false;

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
        cyclingPowerService.addCharacteristic(cyclingPowerControlPointCharacteristic);
        cyclingPowerService.addCharacteristic(sensorLocationCharacteristic);
        BLE.addService(cyclingPowerService);

        batteryService.addCharacteristic(batteryLevelCharacteristic);
        BLE.addService(batteryService);

        // Default feature set: Crank Revolution Data, Offset Compensation (+ Indicator), and single-node flag
        uint32_t defaultFeatures = BleCpsFeature::CrankRevolutionDataSupported |
                                   BleCpsFeature::OffsetCompensationIndicatorSupported |
                                   BleCpsFeature::OffsetCompensationSupported |
                                   BleCpsFeature::DistributedSystemNotSupported;
        uint8_t featureBytes[4];
        memcpy(featureBytes, &defaultFeatures, sizeof(featureBytes));
        cyclingPowerFeatureCharacteristic.writeValue(featureBytes, sizeof(featureBytes));

        sensorLocationCharacteristic.writeValue((uint8_t)SensorLocation::LeftCrank);
        batteryLevelCharacteristic.writeValue((uint8_t)100);

        enableConfigBLEAdvertising();
        enableDebugBLEAdvertising();

        bleInitialized = true;
    }

    bleFeaturesSynced = false;
    BLE.advertise();
    DEBUG_PRINTLN("Advertising as BikePowermeter-Test");
}

void updateBleSensorFeatures(bool dualSided, bool leftConnected, bool rightConnected) {
    if (!bleInitialized) return;
    if (bleFeaturesSynced &&
        dualSided == lastBleDualSided &&
        leftConnected == lastBleLeftActive &&
        rightConnected == lastBleRightActive) {
        return;
    }

    uint32_t featureMask = BleCpsFeature::CrankRevolutionDataSupported |
                           BleCpsFeature::OffsetCompensationIndicatorSupported |
                           BleCpsFeature::OffsetCompensationSupported |
                           BleCpsFeature::DistributedSystemNotSupported;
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

    bleFeaturesSynced  = true;
    lastBleDualSided   = dualSided;
    lastBleLeftActive  = leftConnected;
    lastBleRightActive = rightConnected;
}

void updateCyclingPowerMeasurementCharacteristic(int16_t power, uint16_t crankRevolutions, uint16_t lastCrankTimestamp, bool hasBalance, uint8_t pedalBalanceHalfPercent, bool needsOffsetCompensation) {
    uint16_t flags = BleCpsMeasurementFlags::CrankRevolutionDataPresent;

    if (needsOffsetCompensation) {
        flags |= BleCpsMeasurementFlags::OffsetCompensationIndicator;
    }

    if (hasBalance) {
        flags |= BleCpsMeasurementFlags::PedalPowerBalancePresent |
                 BleCpsMeasurementFlags::PedalPowerBalanceReference;
        // Bit 1 = 1: Pedal Power Balance Reference: 1 = Left pedal (0 = Unknown)
        uint8_t buf[9];
        memcpy(&buf[0], &flags, 2);
        memcpy(&buf[2], &power, 2);
        // Bluetooth SIG spec: native resolution is 0.5% (0..200, e.g. 50.0% -> 100)
        buf[4] = (pedalBalanceHalfPercent <= 200) ? pedalBalanceHalfPercent : 200;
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

bool readCyclingPowerControlPointCommand(uint8_t& opCode) {
    if (!bleInitialized || !cyclingPowerControlPointCharacteristic.written()) {
        return false;
    }

    int len = cyclingPowerControlPointCharacteristic.valueLength();
    if (len < 1) {
        return false;
    }

    opCode = cyclingPowerControlPointCharacteristic.value()[0];
    return true;
}

void sendCyclingPowerControlPointResponse(uint8_t requestOpCode, uint8_t responseValue, bool hasParam, int16_t paramValue) {
    if (!bleInitialized) return;

    // Note: ArduinoBLE 2.1.1 sends an internal indication echo when a BLEWrite | BLEIndicate
    // characteristic is written by the central; polling from loopState() ensures the real
    // 0x20 response indication follows once calibration completes.
    if (hasParam) {
        uint8_t buf[5];
        buf[0] = BleCpsControlOpCode::ResponseCode;
        buf[1] = requestOpCode;
        buf[2] = responseValue;
        memcpy(&buf[3], &paramValue, 2); // little-endian sint16
        cyclingPowerControlPointCharacteristic.writeValue(buf, sizeof(buf));
    } else {
        uint8_t buf[3];
        buf[0] = BleCpsControlOpCode::ResponseCode;
        buf[1] = requestOpCode;
        buf[2] = responseValue;
        cyclingPowerControlPointCharacteristic.writeValue(buf, sizeof(buf));
    }
}

void updateBatteryLevel(uint8_t batteryLevel) {
    batteryLevelCharacteristic.writeValue(batteryLevel);
}

void disableBLEAdvertising() {
    if (!bleInitialized) {
        return;
    }
    BLE.disconnect();
    BLE.stopAdvertise();
    DEBUG_PRINTLN("BLE advertising stopped.");
}