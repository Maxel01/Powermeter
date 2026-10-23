#include "power_measurement.h"
#include "load_cell.h"
#include "cadence_tracker.h"
#include "power_calculator.h"
#include "../ble/ble_debug_communication.h"

// Physical & timing constants
const float CRANK_LENGTH_M   = 0.175f; // 175 mm
const float FUSION_ALPHA     = 0.98f;  // Complementary filter constant
const float LOOP_DT_S        = 0.01f;  // 100 Hz -> 10 ms
const uint32_t LOOP_DT_MS    = 10;
const uint32_t POWER_WINDOW_MS = 500;  // 0.5s moving average

// Modular components
static LoadCell leftLoadCell(PIN_HX711_DT, PIN_HX711_SCK, 0);
static CadenceTracker cadenceTracker(FUSION_ALPHA);
static PowerCalculator powerCalculator(POWER_WINDOW_MS, LOOP_DT_MS);

// Public state variables for BLE and state management
float powerInstant          = 0.0f;
float powerFiltered         = 0.0f;
uint16_t crankRevolutions   = 0;
uint16_t lastCrankTimestamp = 0;
bool hx711Connected         = false;

static uint32_t lastLoopMs  = 0;

void enablePowerMeasurement() {
    leftLoadCell.enable();
    hx711Connected = leftLoadCell.isConnected();

    cadenceTracker.reset();
    powerCalculator.reset();

    imu.enableMeasurement();
    lastLoopMs = millis();
}

void disablePowerMeasurement() {
    leftLoadCell.disable();
    imu.disableMeasurement();
}

bool loopPowerMeasurement(uint32_t now) {
    if (now - lastLoopMs >= LOOP_DT_MS) {
        lastLoopMs += LOOP_DT_MS;
        step(now);
        return true;
    }
    return false;
}

void step(uint32_t now) {
    float omega = readAngularVelocity();
    float accAngle = readAcceleratorAngle();

    leftLoadCell.update(now);
    hx711Connected = leftLoadCell.isConnected();

    cadenceTracker.update(omega, accAngle, LOOP_DT_S);

    float F = hx711Connected ? leftLoadCell.getForceAtTime(now, LOOP_DT_MS) : 0.0f;
    float torque = F * CRANK_LENGTH_M;
    float pInst = torque * omega;

    powerCalculator.addSample(pInst);

    // Export to public variables
    powerInstant = powerCalculator.getInstantPower();
    powerFiltered = powerCalculator.getFilteredPower();
    crankRevolutions = cadenceTracker.getRevolutions();
    lastCrankTimestamp = cadenceTracker.getLastCrankTimestamp();

    updateDebugCharacteristic(
        omega,
        accAngle,
        cadenceTracker.getCrankAngle(),
        leftLoadCell.getFPrev(),
        leftLoadCell.getFNext(),
        crankRevolutions,
        lastCrankTimestamp,
        F,
        torque,
        powerInstant,
        powerFiltered
    );
}

float readAngularVelocity() {
    static float lastOmega = 0.0f;
    float gx = 0, gy = 0, gz = 0;
    if (imu.readGyroscope(gx, gy, gz)) {
        lastOmega = gz * PI / 180.0f;
    }
    return lastOmega;
}

float readAcceleratorAngle() {
    static float accelAngleRad = 0.0f;
    float ax = 0, ay = 0, az = 0;
    if (imu.readAcceleration(ax, ay, az)) {
        accelAngleRad = atan2f(-ax, ay) + PI;
    }
    return accelAngleRad;
}
