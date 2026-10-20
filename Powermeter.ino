/*
  Bike Powermeter
  - Arduino Nano 33 BLE Rev2
  - Advertises Cycling Power Service (0x1818)
  - Measures power, cadence, torque and energy via IMU

  Test: Connect with nRF Connect or any other BLE scanner and subscribe to notifications.
*/

#include <Arduino.h>

#include "src/hal/board_config.h"
#include "src/ble/ble_communication.h"
#include "src/core/power_measurement.h"
#include "src/core/state_management.h"

void setup() {
    Serial.begin(115200);
    while (!Serial && millis() < 2000);
    Serial.println("Powermeter starting...");

    initBoard();
    imu.begin();

    enterAdvertising();
}

void loop() {
    loopState();
}
