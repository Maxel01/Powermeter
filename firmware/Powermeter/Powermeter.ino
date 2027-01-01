/*
  Bike Powermeter
  - Arduino Nano 33 BLE Rev2
  - Advertises Cycling Power Service (0x1818)
  - Measures power, cadence, torque and energy via IMU

  Test: Connect with nRF Connect or any other BLE scanner and subscribe to notifications.
*/

#include <Arduino.h>

#include "src/hal/board_config.h"
#include "src/hal/power_manager.h"
#include "src/calibration/calibration.h"
#include "src/debug/debug_serial.h"
#include "src/ble/ble_communication.h"
#include "src/core/power_measurement.h"
#include "src/core/state_management.h"

#if DEBUG_VIA_SERIAL && DEBUG_VIA_BLE
    #pragma message("Build config: DEBUG_VIA_SERIAL=ON, DEBUG_VIA_BLE=ON")
#elif DEBUG_VIA_SERIAL
    #pragma message("Build config: DEBUG_VIA_SERIAL=ON, DEBUG_VIA_BLE=OFF")
#elif DEBUG_VIA_BLE
    #pragma message("Build config: DEBUG_VIA_SERIAL=OFF, DEBUG_VIA_BLE=ON")
#else
    #pragma message("Build config: RELEASE (DEBUG_VIA_SERIAL=OFF, DEBUG_VIA_BLE=OFF)")
#endif

void setup() {
    initPowerManager();
    initCalibration();

    DEBUG_SERIAL_BEGIN(115200);
    DEBUG_PRINTLN("Powermeter starting...");

    initBoard();
    imu.begin();

    enterAdvertising();
}

void loop() {
    loopState();
}
