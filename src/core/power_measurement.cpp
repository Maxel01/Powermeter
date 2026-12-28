#include "power_measurement.h"
#include "load_cell.h"
#include "cadence_tracker.h"
#include "power_calculator.h"
#include "../ble/ble_communication.h"
#include "../debug/debug_ble.h"

// Physical & timing constants
const float CRANK_LENGTH_M     = 0.175f; // 175 mm
const float FUSION_ALPHA       = 0.98f;  // Complementary filter constant
const float LOOP_DT_S          = 0.01f;  // 100 Hz -> 10 ms
const uint32_t LOOP_DT_MS      = 10;
const uint32_t POWER_WINDOW_MS = 500;    // 0.5s moving average

// Number of loop steps per BLE update interval (e.g. 250 ms / 10 ms = 25 steps)
const int BALANCE_UPDATE_SAMPLES = (int)(BLE_INTERVAL_MS / LOOP_DT_MS);

// Modular components (Dual LoadCell support: isrIndex 0 = Left, isrIndex 1 = Right)
static LoadCell leftLoadCell(PIN_HX711_L_DT, PIN_HX711_L_SCK, 0);
static LoadCell rightLoadCell(PIN_HX711_R_DT, PIN_HX711_R_SCK, 1);
static CadenceTracker cadenceTracker(FUSION_ALPHA);
static PowerCalculator powerCalculator(POWER_WINDOW_MS, LOOP_DT_MS);

// Public state variables for BLE and state management
float powerInstant          = 0.0f;
float powerFiltered         = 0.0f;
uint16_t crankRevolutions   = 0;
uint16_t lastCrankTimestamp = 0;

bool hx711Connected         = false;
bool leftCrankConnected     = false;
bool rightCrankConnected    = false;

bool pedalBalanceAvailable  = false;
uint8_t pedalBalancePercent = 50; // 50% Left / 50% Right default

// Internal balance accumulators
static float balanceSumLeft  = 0.0f;
static float balanceSumRight = 0.0f;
static int balanceSamples    = 0;

static uint32_t lastLoopMs   = 0;

static void checkSensorConnectivity() {
    leftCrankConnected  = leftLoadCell.isConnected();
    rightCrankConnected = rightLoadCell.isConnected();
    hx711Connected      = leftCrankConnected || rightCrankConnected;
}

void enablePowerMeasurement() {
    leftLoadCell.enable();
    rightLoadCell.enable();

    checkSensorConnectivity();
    updateBleSensorFeatures(leftCrankConnected && rightCrankConnected, leftCrankConnected, rightCrankConnected);

    cadenceTracker.reset();
    powerCalculator.reset();

    balanceSumLeft = 0.0f;
    balanceSumRight = 0.0f;
    balanceSamples = 0;
    pedalBalanceAvailable = false;
    pedalBalancePercent = 50;

    imu.enableMeasurement();
    lastLoopMs = millis();
}

void disablePowerMeasurement() {
    leftLoadCell.disable();
    rightLoadCell.disable();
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
    rightLoadCell.update(now);

    checkSensorConnectivity();

    cadenceTracker.update(omega, accAngle, LOOP_DT_S);

    float fLeft  = leftCrankConnected ? leftLoadCell.getForceAtTime(now, LOOP_DT_MS) : 0.0f;
    float fRight = rightCrankConnected ? rightLoadCell.getForceAtTime(now, LOOP_DT_MS) : 0.0f;

    float torque = 0.0f;
    float pInst  = 0.0f;

    if (leftCrankConnected && rightCrankConnected) {
        // Dual-sided mode: sum torque from both crank arms
        float torqueLeft  = fLeft * CRANK_LENGTH_M;
        float torqueRight = fRight * CRANK_LENGTH_M;
        torque = torqueLeft + torqueRight;
        pInst = torque * omega;

        // Accumulate positive work for Pedal Power Balance
        float pLeft  = (torqueLeft > 0.0f && omega > 0.0f) ? (torqueLeft * omega) : 0.0f;
        float pRight = (torqueRight > 0.0f && omega > 0.0f) ? (torqueRight * omega) : 0.0f;

        balanceSumLeft  += pLeft;
        balanceSumRight += pRight;
        balanceSamples++;

        // Update balance dynamically synchronized with the BLE interval
        if (balanceSamples >= BALANCE_UPDATE_SAMPLES) {
            float total = balanceSumLeft + balanceSumRight;
            if (total > 5.0f) {
                pedalBalancePercent = (uint8_t)constrain((int)round((balanceSumLeft / total) * 100.0f), 0, 100);
                pedalBalanceAvailable = true;
            }
            balanceSumLeft  = 0.0f;
            balanceSumRight = 0.0f;
            balanceSamples  = 0;
        }
    } else if (leftCrankConnected) {
        // Single-sided Left: double torque to represent 50:50 total power
        torque = 2.0f * (fLeft * CRANK_LENGTH_M);
        pInst = torque * omega;
        pedalBalanceAvailable = false;
        pedalBalancePercent   = 50;
    } else if (rightCrankConnected) {
        // Single-sided Right: double torque to represent 50:50 total power
        torque = 2.0f * (fRight * CRANK_LENGTH_M);
        pInst = torque * omega;
        pedalBalanceAvailable = false;
        pedalBalancePercent   = 50;
    } else {
        torque = 0.0f;
        pInst = 0.0f;
        pedalBalanceAvailable = false;
    }

    powerCalculator.addSample(pInst);

    // Export public variables
    powerInstant       = powerCalculator.getInstantPower();
    powerFiltered      = powerCalculator.getFilteredPower();
    crankRevolutions   = cadenceTracker.getRevolutions();
    lastCrankTimestamp = cadenceTracker.getLastCrankTimestamp();

    updateDebugCharacteristic(
        omega,
        accAngle,
        cadenceTracker.getCrankAngle(),
        fLeft,
        fRight,
        leftLoadCell.getFPrev(),
        leftLoadCell.getFNext(),
        torque,
        powerInstant,
        powerFiltered,
        crankRevolutions,
        lastCrankTimestamp,
        now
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
