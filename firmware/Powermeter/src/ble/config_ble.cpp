#include "config_ble.h"
#include "../calibration/calibration.h"
#include "../core/power_measurement.h"
#include "../debug/debug_serial.h"

#include <ArduinoBLE.h>
#include <string.h>

namespace {

constexpr char UUID_CONFIG_SERVICE[]     = "6E400010-b0ec-4884-8fea-f66f43393e3f";
constexpr char UUID_CONFIG_CHAR[]        = "6E400011-b0ec-4884-8fea-f66f43393e3f";
constexpr char UUID_CONFIG_STATUS_CHAR[] = "6E400012-b0ec-4884-8fea-f66f43393e3f";
constexpr char UUID_SCALE_CAL_CHAR[]     = "6E400013-b0ec-4884-8fea-f66f43393e3f";

constexpr uint8_t CONFIG_PROTO_VERSION    = 1;
constexpr size_t  CONFIG_PACKET_SIZE      = 16;
constexpr size_t  STATUS_PACKET_SIZE      = 20;
constexpr size_t  SCALE_CAL_CMD_SIZE      = 8;
constexpr size_t  SCALE_CAL_STATUS_SIZE   = 12;
constexpr uint8_t SCALE_CAL_OPCODE_START  = 0x01;
constexpr uint8_t SCALE_CAL_OPCODE_CANCEL = 0x02;
constexpr uint8_t SCALE_CAL_OPCODE_ZERO   = 0x03;

BLEService configService(UUID_CONFIG_SERVICE);
BLECharacteristic configCharacteristic(UUID_CONFIG_CHAR, BLERead | BLEWrite, CONFIG_PACKET_SIZE);
BLECharacteristic configStatusCharacteristic(UUID_CONFIG_STATUS_CHAR, BLERead | BLENotify, STATUS_PACKET_SIZE);
BLECharacteristic scaleCalCharacteristic(UUID_SCALE_CAL_CHAR, BLERead | BLEWrite | BLENotify, SCALE_CAL_STATUS_SIZE);

bool s_configBleInitialized = false;

} // namespace

void enableConfigBLEAdvertising() {
    if (s_configBleInitialized) {
        return;
    }

    configService.addCharacteristic(configCharacteristic);
    configService.addCharacteristic(configStatusCharacteristic);
    configService.addCharacteristic(scaleCalCharacteristic);
    BLE.addService(configService);

    s_configBleInitialized = true;
    syncConfigBleCharacteristic();
    updateConfigStatusBle();
    updateScaleCalBle(true);
}

void syncConfigBleCharacteristic() {
    if (!s_configBleInitialized) {
        return;
    }

    const CalibrationConfig& cfg = getCalibrationConfig();
    uint8_t buf[CONFIG_PACKET_SIZE] = {0};
    buf[0] = CONFIG_PROTO_VERSION;
    buf[1] = cfg.validMask;
    buf[2] = 0; // clearMask is write-only
    buf[3] = 0;
    memcpy(&buf[4],  &cfg.scaleLeft,     4);
    memcpy(&buf[8],  &cfg.scaleRight,    4);
    memcpy(&buf[12], &cfg.crankLengthMm, 4);
    configCharacteristic.writeValue(buf, sizeof(buf));
}

void pollConfigBle() {
    if (!s_configBleInitialized) {
        return;
    }

    if (configCharacteristic.written()) {
        const int len = configCharacteristic.valueLength();
        if (len != static_cast<int>(CONFIG_PACKET_SIZE)) {
            DEBUG_PRINT("[ConfigBLE] Rejected packet with invalid length: ");
            DEBUG_PRINTLN(len);
        } else {
            const uint8_t* raw = configCharacteristic.value();
            if (raw[0] != CONFIG_PROTO_VERSION) {
                DEBUG_PRINT("[ConfigBLE] Rejected unsupported protocol version: ");
                DEBUG_PRINTLN(raw[0]);
            } else {
                CalibrationConfig patch;
                patch.validMask = raw[1];
                const uint8_t clearMask = raw[2];
                memcpy(&patch.scaleLeft,     &raw[4],  4);
                memcpy(&patch.scaleRight,    &raw[8],  4);
                memcpy(&patch.crankLengthMm, &raw[12], 4);

                if (applyAndSaveCalibrationConfig(patch, clearMask)) {
                    DEBUG_PRINT("[ConfigBLE] Updated config | set=0x");
                    DEBUG_PRINT(patch.validMask, HEX);
                    DEBUG_PRINT(" clear=0x");
                    DEBUG_PRINTLN(clearMask, HEX);
                } else {
                    DEBUG_PRINTLN("[ConfigBLE] Failed to apply config update.");
                }
            }
        }

        // Always restore canonical persisted state so client readback reflects reality
        syncConfigBleCharacteristic();
        updateConfigStatusBle();
    }

    if (scaleCalCharacteristic.written()) {
        const int len = scaleCalCharacteristic.valueLength();
        const uint8_t* raw = scaleCalCharacteristic.value();
        if (len >= 1 && raw[0] == SCALE_CAL_OPCODE_CANCEL) {
            scaleCalibrator.cancel();
            DEBUG_PRINTLN("[ConfigBLE] Scale calibration cancelled.");
        } else if (len >= 2 && raw[0] == SCALE_CAL_OPCODE_ZERO) {
            startScaleZeroRef(raw[1], millis());
        } else if (len == static_cast<int>(SCALE_CAL_CMD_SIZE) && raw[0] == SCALE_CAL_OPCODE_START) {
            const uint8_t channel = raw[1];
            float referenceForceN = 0.0f;
            memcpy(&referenceForceN, &raw[4], 4);
            startScaleCalibration(channel, referenceForceN, millis());
        } else {
            DEBUG_PRINT("[ConfigBLE] Rejected scale cal command (len=");
            DEBUG_PRINT(len);
            DEBUG_PRINTLN(").");
        }
        updateScaleCalBle(true);
    }
}

void updateConfigStatusBle() {
    if (!s_configBleInitialized) {
        return;
    }

    const int32_t rawLeft     = static_cast<int32_t>(leftLoadCell.getLastRaw());
    const int32_t rawRight    = static_cast<int32_t>(rightLoadCell.getLastRaw());
    const int32_t offsetLeft  = leftLoadCell.hasValidOffset()  ? static_cast<int32_t>(leftLoadCell.getOffset())  : 0;
    const int32_t offsetRight = rightLoadCell.hasValidOffset() ? static_cast<int32_t>(rightLoadCell.getOffset()) : 0;
    const uint8_t statusFlags = getCalibrationStatusFlags();
    const uint8_t ledCode     = static_cast<uint8_t>(getLedStatusCode());

    uint8_t buf[STATUS_PACKET_SIZE] = {0};
    memcpy(&buf[0],  &rawLeft,     4);
    memcpy(&buf[4],  &rawRight,    4);
    memcpy(&buf[8],  &offsetLeft,  4);
    memcpy(&buf[12], &offsetRight, 4);
    buf[16] = statusFlags;
    buf[17] = ledCode;
    configStatusCharacteristic.writeValue(buf, sizeof(buf));
}

void updateScaleCalBle(bool force) {
    if (!s_configBleInitialized) {
        return;
    }

    const bool dirty = scaleCalibrator.consumeDirty();
    if (!force && !dirty) {
        return;
    }

    const ScaleCalStatus s = scaleCalibrator.getStatus();
    uint8_t buf[SCALE_CAL_STATUS_SIZE] = {0};
    buf[0] = static_cast<uint8_t>(s.result);
    buf[1] = s.channel;
    memcpy(&buf[2], &s.sampleCount,   2);
    memcpy(&buf[4], &s.targetSamples, 2);
    memcpy(&buf[8], &s.computedScale, 4);
    scaleCalCharacteristic.writeValue(buf, sizeof(buf));

    if (s.result == ScaleCalResult::Success) {
        syncConfigBleCharacteristic();
    }
}
