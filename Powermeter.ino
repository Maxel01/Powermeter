/*
  Bike Powermeter - BLE Testsketch
  - Arduino Nano 33 BLE Rev2
  - Advertises Cycling Power Service (0x1818)
  - Simuliert Leistung / Trittfrequenz / Drehmoment / Energie zum Testen

  Test: Mit nRF Connect oder einem anderen BLE-Scanner verbinden und Notifications abonnieren.
*/

#include <Arduino.h>
#include <ArduinoBLE.h>
#include "imu_sensor.h"

#include "ble_communication.h"
#include "power_measurement.h"

const uint32_t BLE_INTERVAL_MS   = 250;   // 4Hz
unsigned long lastBleMs = 0;

void imuInterrupt() {
    uint16_t status = 0;
    int8_t rslt = bmi2_get_int_status(&status, IMU.dev);

    if (status & BMI2_ANY_MOT_INT_MASK) {
        Serial.print(status);
        Serial.println(" Got any motion event!");
    }
    if (status & BMI2_NO_MOT_INT_MASK) {
        Serial.print(status);
        Serial.println(" Got no motion event!");
    }

}

void setup() {
    Serial.begin(115200);
    while (!Serial && millis() < 2000);
    Serial.println("Powermeter starting...");

    setupBLE();

    IMU.onInterrupt(imuInterrupt);
    if (!IMU.begin()) {
        Serial.println("Failed to initialize IMU!");
        while (1);
    }
    
    Serial.println(IMU.gyroscopeSampleRate());
    setupPowerMeasurement();
}

void loop() {
    BLEDevice central = BLE.central();
    BLE.poll();

    uint32_t now = millis();
    loopPowerMeasurement();

    if (central && now - lastBleMs >= BLE_INTERVAL_MS) {
        lastBleMs = now;
        updateCyclingPowerMeasurementCharacteristic(powerFiltered, crankRevolutions, lastCrankTimestamp);
    }

}