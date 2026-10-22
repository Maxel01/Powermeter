#include "power_measurement.h"
#include "../ble/ble_debug_communication.h"

const float CRANK_LENGTH_M = 0.175f; // 175 mm
const float FUSION_ALPHA = 0.98f; // complementary filter constant for angle calculation

// Timing constants
const float LOOP_DT_S      = 0.01f;   // 100 Hz → 10 ms
const uint32_t LOOP_DT_MS  = 10;

const uint32_t POWER_WINDOW_MS   = 500;   // 0.5s
const int      POWER_WINDOW_SIZE = POWER_WINDOW_MS / LOOP_DT_MS; // 500 / 10 = 50 samples

uint32_t lastLoopMs    = 0;

// -------- Force measurement variables --------
float F_prev = 0.0f;
float F_next = 0.0f;
uint32_t t_prev = 0;
uint32_t t_next = 0;
bool forceInitialized = false;

// -------- Power measurement variables --------
float powerBuffer[POWER_WINDOW_SIZE];
int   powerIndex       = 0;
bool  powerBufferFull  = false;
float powerSum         = 0.0f;
float powerInstant     = 0.0f;
float powerFiltered    = 0.0f;

// -------- Cadence variables --------
float crankAngle = 0.0f;
uint16_t crankRevolutions = 0;
uint16_t lastCrankTimestamp = 0;

// Hardware configuration
HX711 hx711;
static bool hx711Initialized = false;
bool hx711Connected = false;

static void ensureHx711Initialized() {
    if (!hx711Initialized) {
        // fastProcessor = false, doReset = false:
        // Setting doReset to false is CRITICAL: it prevents a blocking infinite loop in read() when disconnected!
        hx711.begin(PIN_HX711_DT, PIN_HX711_SCK, false, false);
        hx711Initialized = true;
    }
}

void enablePowerMeasurement() {
    ensureHx711Initialized();
    hx711.power_up();

    // Check with a short 50ms timeout if HX711 is actually connected and responding
    if (hx711.wait_ready_timeout(50)) {
        hx711Connected = true;
        Serial.println("[HX711] Sensor connected and ready.");
    } else {
        hx711Connected = false;
        Serial.println("[HX711] Warning: Sensor not detected or not ready!");
    }

    t_prev = millis();
    t_next = millis();
    forceInitialized = false;

    imu.enableMeasurement();
    lastLoopMs = millis();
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
    updateForce(now);

    updateCadence(omega, accAngle);
    float F = hx711Connected ? getForceAtTime(now) : 0.0f;
    float torque = F * CRANK_LENGTH_M;
    powerInstant = torque * omega;
    addPowerSample(powerInstant);
    //Serial.println();
    updateDebugCharacteristic(omega, accAngle, crankAngle, F_prev, F_next,
        crankRevolutions, lastCrankTimestamp, F, torque, powerInstant, powerFiltered);
}

float readAngularVelocity() {
    float gx = 0, gy = 0, gz = 0;
    if (imu.gyroscopeAvailable()) {
        imu.readGyroscope(gx, gy, gz);
        return gz * PI / 180.0f;
    } else {
        Serial.println("Gyro not available");
    }
    return 0.0f;
}

float readAcceleratorAngle() {
    static float accelAngleRad = 0.0f;
    float ax = 0, ay = 0, az = 0;
    if (imu.accelerationAvailable()) {
        imu.readAcceleration(ax, ay, az);
        accelAngleRad = atan2f(-ax, ay) + PI;
    } else {
        //Serial.println("Acc not available");
    }
    return accelAngleRad;
}

void updateForce(uint32_t now) {
    if (!hx711.is_ready()) {
        // If no new sample has arrived for > 500 ms, consider sensor disconnected/offline
        if (now - t_next > 500) {
            if (hx711Connected) {
                Serial.println("[HX711] Timeout: No data received for > 500ms.");
                hx711Connected = false;
            }
            F_prev = 0.0f;
            F_next = 0.0f;
        }
        return;
    }

    hx711Connected = true;
    long raw = hx711.read();
    float F_newton = raw; // * FORCE_SCALE;

    if (!forceInitialized) {
        F_prev = F_newton;
        F_next = F_newton;
        t_prev = now;
        t_next = now;
        forceInitialized = true;
        return;
    }

    F_prev = F_next;
    t_prev = t_next;

    F_next = F_newton;
    t_next = now;
}

void updateCadence(float omega, float accAngle) {
    static float lastAngle = 0.0f;

    float predicted = crankAngle + omega * LOOP_DT_S;
    if (predicted >= 2*PI) predicted -= 2*PI;
    if (predicted < 0)     predicted += 2*PI;

    float diff = accAngle - predicted;
    diff = fmodf(diff + PI, 2*PI);
    if (diff < 0) 
        diff += 2*PI;
    diff -= PI;

    crankAngle = predicted + (1.0f - FUSION_ALPHA) * diff;
    if (crankAngle >= 2*PI) crankAngle -= 2*PI;
    if (crankAngle < 0)     crankAngle += 2*PI;

    if (lastAngle > PI && crankAngle < PI) {
        crankRevolutions++;
        lastCrankTimestamp = getCrankTimestamp();
    }

    lastAngle = crankAngle;
}

float getForceAtTime(uint32_t now) {
    if (!forceInitialized) {
        return 0.0f;
    }

    if (t_next == t_prev) {
        return F_next;
    } else if (now <= t_prev) {
        return F_prev;
    } else if (now >= t_next) {
        return F_next;
    }

    float alpha = (float)(now - t_prev) / (float)(t_next - t_prev);
    return F_prev + alpha * (F_next - F_prev);
}

void addPowerSample(float power) {
    if (powerBufferFull) {
        powerSum -= powerBuffer[powerIndex];
    }

    powerBuffer[powerIndex] = power;
    powerSum += power;

    powerIndex++;
    if (powerIndex >= POWER_WINDOW_SIZE) {
        powerIndex = 0;
        powerBufferFull = true;
    }

    if (powerBufferFull) {
        powerFiltered = powerSum / POWER_WINDOW_SIZE;
    } else {
        int count = powerIndex;
        if (count == 0) count = 1;
        powerFiltered = powerSum / count;
    }
}


uint16_t getCrankTimestamp() {
    // Unit: 1/1024 seconds, as per BLE Cycling Power spec
    return (uint16_t)(micros() * 1024UL / 1000000UL);
}

void disablePowerMeasurement() {
    ensureHx711Initialized();
    hx711.power_down();
    imu.disableMeasurement();
}