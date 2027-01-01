/*
  XIAO nRF52840 Sense - LSM6DS3TR-C Read Timing Benchmark
  Compares three I2C read strategies at the default Wire1 clock (100 kHz):
    1) Current firmware: 6 separate register reads (ax, ay, az, gx, gy, gz)
    2) Needed axes only: 3 separate register reads (ax, ay, gz)
    3) Single 6-byte burst read (0x26..0x2B: OUTZ_L_G .. OUTY_H_XL)
*/

#include <Arduino.h>
#include <Wire.h>
#include <LSM6DS3.h>
#include <limits.h>

static constexpr uint32_t BENCH_ITERATIONS = 500;
static constexpr float LOOP_PERIOD_US = 10000.0f; // 100 Hz tick (10 ms)

static LSM6DS3 lsm(I2C_MODE, 0x6A);
static volatile float g_sink = 0.0f;

struct BenchResult {
    const char* name;
    uint32_t minUs;
    uint32_t maxUs;
    float avgUs;
    float ax;
    float ay;
    float gz;
};

static BenchResult runBenchmark(const char* name, void (*fn)(float&, float&, float&)) {
    uint32_t minUs = UINT32_MAX;
    uint32_t maxUs = 0;
    uint64_t totalUs = 0;
    float ax = 0.0f, ay = 0.0f, gz = 0.0f;

    // Warmup read
    fn(ax, ay, gz);

    for (uint32_t i = 0; i < BENCH_ITERATIONS; ++i) {
        const uint32_t t0 = micros();
        fn(ax, ay, gz);
        const uint32_t dt = micros() - t0;

        if (dt < minUs) minUs = dt;
        if (dt > maxUs) maxUs = dt;
        totalUs += dt;
        g_sink = ax + ay + gz;
    }

    BenchResult res;
    res.name = name;
    res.minUs = minUs;
    res.maxUs = maxUs;
    res.avgUs = static_cast<float>(totalUs) / static_cast<float>(BENCH_ITERATIONS);
    res.ax = ax;
    res.ay = ay;
    res.gz = gz;
    return res;
}

static void readCurrent6(float& ax, float& ay, float& gz) {
    ax = lsm.readFloatAccelX();
    ay = lsm.readFloatAccelY();
    float az = lsm.readFloatAccelZ();
    float gx = lsm.readFloatGyroX();
    float gy = lsm.readFloatGyroY();
    gz = -lsm.readFloatGyroZ();
    g_sink = az + gx + gy;
}

static void readNeeded3(float& ax, float& ay, float& gz) {
    ax = lsm.readFloatAccelX();
    ay = lsm.readFloatAccelY();
    gz = -lsm.readFloatGyroZ();
}

static void readBurst6Bytes(float& ax, float& ay, float& gz) {
    uint8_t buf[6] = {0};
    lsm.readRegisterRegion(buf, LSM6DS3_ACC_GYRO_OUTZ_L_G, 6);

    const int16_t gzRaw = static_cast<int16_t>(static_cast<uint16_t>(buf[0]) | (static_cast<uint16_t>(buf[1]) << 8));
    const int16_t axRaw = static_cast<int16_t>(static_cast<uint16_t>(buf[2]) | (static_cast<uint16_t>(buf[3]) << 8));
    const int16_t ayRaw = static_cast<int16_t>(static_cast<uint16_t>(buf[4]) | (static_cast<uint16_t>(buf[5]) << 8));

    gz = -lsm.calcGyro(gzRaw);
    ax = lsm.calcAccel(axRaw);
    ay = lsm.calcAccel(ayRaw);
}

static void printResult(const BenchResult& r, float baselineAvgUs) {
    const float pctOf10ms = (r.avgUs / LOOP_PERIOD_US) * 100.0f;
    const float speedup = (r.avgUs > 0.0f) ? (baselineAvgUs / r.avgUs) : 0.0f;

    Serial.print(r.name);
    Serial.print(" | min=");
    Serial.print(r.minUs);
    Serial.print(" us | avg=");
    Serial.print(r.avgUs, 1);
    Serial.print(" us | max=");
    Serial.print(r.maxUs);
    Serial.print(" us | ");
    Serial.print(pctOf10ms, 1);
    Serial.print("% of 10ms | ");
    Serial.print(speedup, 2);
    Serial.print("x | ax=");
    Serial.print(r.ax, 3);
    Serial.print(" ay=");
    Serial.print(r.ay, 3);
    Serial.print(" gz=");
    Serial.println(r.gz, 2);
}

void setup() {
    Serial.begin(115200);
    while (!Serial && millis() < 3000) {}

    Wire1.setClock(400000);
    pinMode(PIN_LSM6DS3TR_C_POWER, OUTPUT);
    digitalWrite(PIN_LSM6DS3TR_C_POWER, HIGH);
    delay(10);

    lsm.settings.accelRange = 4;   // ±4g
    lsm.settings.gyroRange = 1000; // ±1000 dps

    if (lsm.begin() != 0) {
        Serial.println("Failed to initialize LSM6DS3!");
        while (1) delay(1000);
    }

    // Match ImuLsm6ds3::enableMeasurement() exactly (default Wire1 clock = 100 kHz)
    uint8_t ctrl6 = 0;
    lsm.readRegister(&ctrl6, LSM6DS3_ACC_GYRO_CTRL6_C);
    lsm.writeRegister(LSM6DS3_ACC_GYRO_CTRL6_C, ctrl6 & ~LSM6DS3_ACC_GYRO_LP_XL_ENABLED);
    lsm.writeRegister(LSM6DS3_ACC_GYRO_CTRL1_XL,
                      LSM6DS3_ACC_GYRO_ODR_XL_104Hz | LSM6DS3_ACC_GYRO_FS_XL_4g | LSM6DS3_ACC_GYRO_BW_XL_50Hz);
    lsm.writeRegister(LSM6DS3_ACC_GYRO_CTRL2_G,
                      LSM6DS3_ACC_GYRO_ODR_G_104Hz | LSM6DS3_ACC_GYRO_FS_G_1000dps);

    delay(50);
    Serial.println("LSM6DS3TR-C Read Benchmark ready (Wire1 100 kHz vs 400 kHz, N=500)");
}

void loop() {
    Serial.println("--- 100 kHz ---");
    Wire1.setClock(100000);
    const BenchResult r1_100 = runBenchmark("1) 6 separate reads", readCurrent6);
    const BenchResult r2_100 = runBenchmark("2) 3 separate reads", readNeeded3);
    const BenchResult r3_100 = runBenchmark("3) 6-byte burst    ", readBurst6Bytes);

    printResult(r1_100, r1_100.avgUs);
    printResult(r2_100, r1_100.avgUs);
    printResult(r3_100, r1_100.avgUs);

    Serial.println("--- 400 kHz (speedup vs 100 kHz 6-read baseline) ---");
    Wire1.setClock(400000);
    const BenchResult r1_400 = runBenchmark("1) 6 separate reads", readCurrent6);
    const BenchResult r2_400 = runBenchmark("2) 3 separate reads", readNeeded3);
    const BenchResult r3_400 = runBenchmark("3) 6-byte burst    ", readBurst6Bytes);

    printResult(r1_400, r1_100.avgUs);
    printResult(r2_400, r1_100.avgUs);
    printResult(r3_400, r1_100.avgUs);

    delay(3000);
}
