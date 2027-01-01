#include "power_measurement.h"
#include "load_cell.h"
#include "cadence_tracker.h"
#include "power_calculator.h"
#include "zero_calibration.h"
#include "../ble/ble_communication.h"
#include "../hal/power_manager.h"
#include "../debug/debug_ble.h"
#include "../debug/debug_serial.h"

// Physical & timing constants
const float CRANK_LENGTH_M            = 0.175f; // 175 mm
const float FUSION_ALPHA              = 0.98f;  // Complementary filter constant
const float LOOP_DT_S                 = 0.01f;  // 100 Hz -> 10 ms
const uint32_t LOOP_DT_MS             = 10;
const uint32_t POWER_COAST_TIMEOUT_MS = 2000;   // Drop power to 0 W after 2 s without a revolution

// Modular components (Dual LoadCell support: isrIndex 0 = Left, isrIndex 1 = Right)
static LoadCell leftLoadCell(PIN_HX711_L_DT, PIN_HX711_L_SCK, 0);
static LoadCell rightLoadCell(PIN_HX711_R_DT, PIN_HX711_R_SCK, 1);
static CadenceTracker cadenceTracker(FUSION_ALPHA);
static PowerCalculator powerCalculator(POWER_COAST_TIMEOUT_MS);
static ZeroCalibrator zeroCalibrator(leftLoadCell, rightLoadCell, powerCalculator);

// Public state variables for BLE and state management
float powerInstant          = 0.0f;
float powerFiltered         = 0.0f;
uint16_t crankRevolutions   = 0;
uint16_t lastCrankTimestamp = 0;

bool hx711Connected         = false;
bool leftCrankConnected     = false;
bool rightCrankConnected    = false;

bool pedalBalanceAvailable      = false;
uint8_t pedalBalanceHalfPercent = 100; // 50.0% Left / 50.0% Right default (0.5% steps)
bool needsOffsetCompensation    = false;

// Internal balance accumulators
static float balanceSumLeft      = 0.0f;
static float balanceSumRight     = 0.0f;
static bool balanceHasRev        = false;
static uint32_t balanceLastRevMs = 0;

static uint32_t lastLoopMs   = 0;
static float lastOmega       = 0.0f;
static float lastAccelAngleRad = 0.0f;

static void checkSensorConnectivity() {
    leftCrankConnected  = leftLoadCell.isConnected();
    rightCrankConnected = rightLoadCell.isConnected();
    hx711Connected      = leftCrankConnected || rightCrankConnected;
}

void enablePowerMeasurement() {
    long retainedOffset = 0;
    if (getRetainedZeroOffset(0, retainedOffset)) {
        leftLoadCell.setOffset(retainedOffset);
        DEBUG_PRINT("[ZeroCal] Restored retained Left offset: ");
        DEBUG_PRINTLN(retainedOffset);
    }
    if (getRetainedZeroOffset(1, retainedOffset)) {
        rightLoadCell.setOffset(retainedOffset);
        DEBUG_PRINT("[ZeroCal] Restored retained Right offset: ");
        DEBUG_PRINTLN(retainedOffset);
    }

    leftLoadCell.enable();
    rightLoadCell.enable();

    checkSensorConnectivity();
    updateBleSensorFeatures(leftCrankConnected && rightCrankConnected, leftCrankConnected, rightCrankConnected);

    cadenceTracker.reset();
    powerCalculator.reset();
    zeroCalibrator.cancel();

    balanceSumLeft = 0.0f;
    balanceSumRight = 0.0f;
    balanceHasRev = false;
    balanceLastRevMs = 0;
    pedalBalanceAvailable = false;
    pedalBalanceHalfPercent = 100;
    needsOffsetCompensation = false;

    imu.enableMeasurement();
    lastOmega = 0.0f;
    lastAccelAngleRad = 0.0f;
    lastLoopMs = millis();
}

void disablePowerMeasurement() {
    zeroCalibrator.cancel();
    leftLoadCell.disable();
    rightLoadCell.disable();
    imu.disableMeasurement();
}

void pollZeroCalibration(uint32_t now) {
    checkSensorConnectivity();
    zeroCalibrator.pollBleControlPoint(now);
}

bool loopPowerMeasurement(uint32_t now) {
    if (now - lastLoopMs >= LOOP_DT_MS) {
        lastLoopMs += LOOP_DT_MS;
        step(now);
        return true;
    }
    return false;
}

uint32_t getNextMeasurementDelayMs(uint32_t now) {
    const uint32_t elapsed = now - lastLoopMs;
    if (elapsed >= LOOP_DT_MS) {
        return 0;
    }
    return LOOP_DT_MS - elapsed;
}

void step(uint32_t now) {
    float ax = 0.0f, ay = 0.0f, gz = 0.0f;
    if (imu.readCrankMotion(ax, ay, gz)) {
        lastOmega = gz * PI / 180.0f;
        lastAccelAngleRad = atan2f(-ax, ay) + PI;
    }
    const float omega = lastOmega;
    const float accAngle = lastAccelAngleRad;

    bool leftUpdated  = leftLoadCell.update(now);
    bool rightUpdated = rightLoadCell.update(now);

    checkSensorConnectivity();
    zeroCalibrator.update(now, omega, leftUpdated, rightUpdated);

    bool revCompleted = cadenceTracker.update(omega, accAngle, LOOP_DT_S);

    float fLeft  = leftCrankConnected ? leftLoadCell.getForceAtTime(now, LOOP_DT_MS) : 0.0f;
    float fRight = rightCrankConnected ? rightLoadCell.getForceAtTime(now, LOOP_DT_MS) : 0.0f;

    float torqueLeft  = 0.0f;
    float torqueRight = 0.0f;
    float torque      = 0.0f;
    float pInst       = 0.0f;
    bool dualSided    = leftCrankConnected && rightCrankConnected;

    if (dualSided) {
        // Dual-sided mode: sum torque from both crank arms
        torqueLeft  = fLeft * CRANK_LENGTH_M;
        torqueRight = fRight * CRANK_LENGTH_M;
        torque = torqueLeft + torqueRight;
        pInst = torque * omega;
    } else if (leftCrankConnected) {
        // Single-sided Left: double torque to represent 50:50 total power
        torque = 2.0f * (fLeft * CRANK_LENGTH_M);
        pInst = torque * omega;
    } else if (rightCrankConnected) {
        // Single-sided Right: double torque to represent 50:50 total power
        torque = 2.0f * (fRight * CRANK_LENGTH_M);
        pInst = torque * omega;
    }

    powerCalculator.addSample(pInst, omega, revCompleted, now);

    if (dualSided) {
        // Accumulate positive work for Pedal Power Balance per full revolution
        float pLeft  = (torqueLeft > 0.0f && omega > 0.0f) ? (torqueLeft * omega) : 0.0f;
        float pRight = (torqueRight > 0.0f && omega > 0.0f) ? (torqueRight * omega) : 0.0f;

        if (revCompleted) {
            if (balanceHasRev && (now - balanceLastRevMs) <= POWER_COAST_TIMEOUT_MS) {
                float total = balanceSumLeft + balanceSumRight;
                if (total > 5.0f) {
                    pedalBalanceHalfPercent = (uint8_t)constrain((int)roundf((balanceSumLeft / total) * 200.0f), 0, 200);
                    pedalBalanceAvailable = true;
                }
            }
            balanceSumLeft   = pLeft;
            balanceSumRight  = pRight;
            balanceLastRevMs = now;
            balanceHasRev    = true;
        } else if (powerCalculator.isCoasting()) {
            balanceSumLeft  = 0.0f;
            balanceSumRight = 0.0f;
            balanceHasRev   = false;
        } else if (balanceHasRev) {
            if ((now - balanceLastRevMs) > POWER_COAST_TIMEOUT_MS) {
                balanceSumLeft  = 0.0f;
                balanceSumRight = 0.0f;
                balanceHasRev   = false;
            } else {
                balanceSumLeft  += pLeft;
                balanceSumRight += pRight;
            }
        }
    } else {
        balanceSumLeft        = 0.0f;
        balanceSumRight       = 0.0f;
        balanceHasRev         = false;
        pedalBalanceAvailable   = false;
        pedalBalanceHalfPercent = 100;
    }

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
