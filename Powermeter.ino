/*
  Bike Powermeter - BLE Testsketch
  - Arduino Nano 33 BLE Rev2
  - Advertises Cycling Power Service (0x1818)
  - Simuliert Leistung / Trittfrequenz / Drehmoment / Energie zum Testen

  Test: Mit nRF Connect oder einem anderen BLE-Scanner verbinden und Notifications abonnieren.
*/

#include <Arduino.h>

#include "imu_sensor.h"
#include "ble_communication.h"
#include "power_measurement.h"
#include "state_management.h"

void setup() {
    Serial.begin(115200);
    while (!Serial && millis() < 2000);
    Serial.println("Powermeter starting...");

    enterAdvertising();
}

void loop() {
    loopState();
}
