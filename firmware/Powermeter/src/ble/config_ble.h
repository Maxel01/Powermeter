#pragma once
#include <Arduino.h>

// Always-on BLE Calibration & Configuration Service (active in both Debug and Release builds)
//
// Service UUID: 6E400010-b0ec-4884-8fea-f66f43393e3f
//
// Config Characteristic (Read | Write, 16 bytes):
//   UUID: 6E400011-b0ec-4884-8fea-f66f43393e3f
//   [0]     uint8_t  version (1)
//   [1]     uint8_t  validMask (Read: currently valid fields; Write: fields to set/update)
//   [2]     uint8_t  clearMask (Read: 0; Write: fields to explicitly clear)
//   [3]     uint8_t  reserved (0)
//   [4..7]  float    scaleLeft [N / count]
//   [8..11] float    scaleRight [N / count]
//   [12..15] float   crankLengthMm [mm]
//
// Status / Live Raw Characteristic (Read | Notify, 20 bytes):
//   UUID: 6E400012-b0ec-4884-8fea-f66f43393e3f
//   [0..3]   int32_t  rawLeft
//   [4..7]   int32_t  rawRight
//   [8..11]  int32_t  offsetLeft (0 if unset)
//   [12..15] int32_t  offsetRight (0 if unset)
//   [16]     uint8_t  statusFlags (CalStatusFlag::*)
//   [17]     uint8_t  ledStatusCode (LedStatusCode)
//   [18..19] uint16_t reserved (0)
//
// Native Scale Calibration Characteristic (Read | Write | Notify, 12 bytes):
//   UUID: 6E400013-b0ec-4884-8fea-f66f43393e3f
//   Write command (8 bytes):
//     [0]     uint8_t  opCode (0x01 = Start loaded, 0x02 = Cancel, 0x03 = Measure unloaded 90° ref)
//     [1]     uint8_t  channel (0 = Left, 1 = Right)
//     [2..3]  uint16_t reserved (0)
//     [4..7]  float    referenceForceN [N] (only used for opCode 0x01)
//   Read / Notify status (12 bytes):
//     [0]      uint8_t  result (ScaleCalResult, 11 = ZeroReady)
//     [1]      uint8_t  channel (0 = Left, 1 = Right)
//     [2..3]   uint16_t sampleCount
//     [4..5]   uint16_t targetSamples
//     [6..7]   uint16_t reserved (0)
//     [8..11]  float    computedScale

void enableConfigBLEAdvertising();
void syncConfigBleCharacteristic();
void pollConfigBle();
void updateConfigStatusBle();
void updateScaleCalBle(bool force = false);
