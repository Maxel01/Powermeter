/*
  Bike Powermeter - BLE Testsketch
  - Arduino Nano 33 BLE Rev2
  - Advertises Cycling Power Service (0x1818)
  - Simuliert Leistung / Trittfrequenz / Drehmoment / Energie zum Testen

  Test: Mit nRF Connect oder einem anderen BLE-Scanner verbinden und Notifications abonnieren.
*/

#include <Arduino.h>
#include <ArduinoBLE.h>
#include "Arduino_BMI270_BMM150.h"

#include "ble_communication.h"
#include "power_measurement.h"

const unsigned long measInterval = 1000; // ms
unsigned long lastMillis = 0;

// Simulated state
float simPower = 0.0f;   // W
float simCadence = 60.0f; // RPM
float simTorque = 2.0f;   // Nm
float energyWh = 0.0f;
int simStep = 0;
uint16_t crankRevolutions = 0;
uint16_t lastCrankTimestamp = 0;

void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 2000);
  Serial.println("Powermeter starting...");

  setupBLE();
  if (!IMU.begin()) {
    Serial.println("Failed to initialize IMU!");
    while (1);
  }
  
  Serial.println(IMU.gyroscopeSampleRate());
  setupPowerMeasurement();
  lastMillis = millis();
}

void loop() {
  BLEDevice central = BLE.central();

  unsigned long now = millis();
  loopPowerMeasurement();
  if (now - lastMillis >= measInterval) {
    float dt = (now - lastMillis) / 1000.0f;
    lastMillis = now;
    simulateAndNotify(dt);
  }

  if (central) {
    Serial.print("Connected to central: "); Serial.println(central.address());
    while (central.connected()) {
      BLE.poll();
      unsigned long now2 = millis();
      if (now2 - lastMillis >= measInterval) {
        float dt = (now2 - lastMillis) / 1000.0f;
        lastMillis = now2;
        simulateAndNotify(dt);
      }
      delay(10);
    }
    Serial.println("Central disconnected");
  }
}

void simulateAndNotify(float dt_seconds) {
  // simple simulation: power cycles between 0 and 300W
  simStep = (simStep + 1) % 60;
  simPower = 150.0f + 150.0f * sinf(simStep * (2.0f * PI / 60.0f));
  // cadence correlates weakly with power
  simCadence = 60.0f + (simPower - 150.0f) * 0.1f;
  // torque = power / omega
  float omega = (simCadence / 60.0f) * 2.0f * PI; // rad/s
  if (omega > 0.001f) simTorque = simPower / omega; else simTorque = 0.0f;

  energyWh += simPower * (dt_seconds / 3600.0f);

  uint16_t timestamp = getCrankTimestamp1024();

  // Serial output
  Serial.print("Sim P: "); Serial.print(simPower, 1);
  Serial.print(" W, Cadence: "); Serial.print(60 * 1024 / (timestamp - lastCrankTimestamp), 1);
  Serial.print(" RPM, Torque: "); Serial.print(simTorque, 3);
  Serial.print(" Nm, E: "); Serial.print(energyWh, 4); Serial.println(" Wh");

  // BLE updates
  int16_t p16 = (int16_t)round(simPower);
  crankRevolutions++;
  lastCrankTimestamp = timestamp;

  updateCyclingPowerMeasurementCharacteristic(p16, crankRevolutions, lastCrankTimestamp);
}

uint16_t getCrankTimestamp1024() {
    return (uint16_t)(micros() / 1000000.0f * 1024.0f);
}