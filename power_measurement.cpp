#include "power_measurement.h"
#include "ble_debug_communication.h"

const float CRANK_LENGTH_M = 0.175f; // 175 mm
const float FUSION_ALPHA = 0.98f; // complementary filter constant for angle calculation

// Timing constants
const float LOOP_DT_S      = 0.01f;   // 100 Hz → 10 ms
const uint32_t LOOP_DT_MS  = 10;

const uint32_t POWER_WINDOW_MS   = 500;   // 0.5s
const int      POWER_WINDOW_SIZE = POWER_WINDOW_MS / LOOP_DT_MS; // 500 / 10 = 50 Samples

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
const int DATA_PIN = 2;
const int CLOCK_PIN = 3;
HX711 hx711;

void enablePowerMeasurement() {
    /* hx711.power_up();
    delay(1000);
    hx711.begin(DATA_PIN, CLOCK_PIN);
    // hx711.set_rate_80SPS(); HARDWARE change needed
    hx711.set_gain(HX711_CHANNEL_A_GAIN_128); */
    enableImuMeasurementSensor();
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
    float F = getForceAtTime(now);
    float torque = F * CRANK_LENGTH_M;
    powerInstant = torque * omega;
    addPowerSample(powerInstant);
    //Serial.println();
    updateDebugCharacteristic(omega, accAngle, crankAngle, F_prev, F_next,
        crankRevolutions, lastCrankTimestamp, F, torque, powerInstant, powerFiltered);
}

float readAngularVelocity() {
    float gx = 0, gy = 0, gz = 0;
    if (imuMeasurementSensor.gyroscopeAvailable()) {
        imuMeasurementSensor.readGyroscope(gx, gy, gz);
        return gz * PI / 180.0f;
    } else {
        Serial.println("Gyro not available");
    }
    return 0.0f;
}

float readAcceleratorAngle() {
    static float accelAngleRad = 0.0f;
    float ax = 0, ay = 0, az = 0;
    if (imuMeasurementSensor.accelerationAvailable()) {
        imuMeasurementSensor.readAcceleration(ax, ay, az);
        accelAngleRad = atan2f(-ax, ay) + PI;
    } else {
        //Serial.println("Acc not available");
    }
    return accelAngleRad;
}

void updateForce(uint32_t now) {
    /*if (!hx711.is_ready()) {
        return;
    }

    long raw = hx711.read();*/
    // TODO: HX711 nicht verbunden – Platzhalterwert 1 N wird verwendet.
    // Wenn HX711 verbunden: hx711-Block oben einkommentieren und FORCE_SCALE kalibrieren.
    long raw = 1;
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
    // 1/1024 Sekunden Einheit gemaess BLE Cycling Power Spec
    return (uint16_t)(micros() * 1024UL / 1000000UL);
}

void disablePowerMeasurement() {
    // TODO: IMU deaktivieren wenn HX711 verbunden
    // disableImuMeasurementSensor();
    // hx711.power_down();
}