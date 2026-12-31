/*
  Arduino Nano 33 BLE Rev2 - BMI270 Read Timing Benchmark
  Compares four I2C read strategies at Wire1 100 kHz and 400 kHz (note: Nano 33 BLE
  firmware already sets Wire1 to 400 kHz in ImuBmi270::begin()):
    1) Current firmware: 2x BoschSensorClass reads (readAcceleration + readGyroscope)
    2) Single bmi2_get_sensor_data() call
    3) Single 12-byte register burst (0x0C..0x17: ACC_X_LSB .. GYR_Z_MSB)
    4) Minimal 4B + 2B register reads (ACC X/Y + GYR Z)
*/

#include <Arduino.h>
#include <Wire.h>
#include <Arduino_BMI270_BMM150.h>
#include <limits.h>

static constexpr uint32_t BENCH_ITERATIONS = 500;
static constexpr float LOOP_PERIOD_US = 10000.0f; // 100 Hz tick (10 ms)

static constexpr uint8_t GYRO_RANGE = BMI2_GYR_RANGE_1000;
static constexpr float GYRO_SCALE = static_cast<float>(1U << GYRO_RANGE); // 2.0f
static constexpr float INT16_TO_G = 8192.0f;                              // ±4g
static constexpr float INT16_TO_DPS = 16.384f * GYRO_SCALE;               // ±1000 dps

class BenchBmi270 : public BoschSensorClass {
public:
    explicit BenchBmi270(TwoWire& wire = Wire1) : BoschSensorClass(wire), bmiDev(nullptr) {}

    struct bmi2_dev* device() const { return bmiDev; }

protected:
    int8_t configure_sensor(struct bmi2_dev* dev) override {
        this->bmiDev = dev;
        int8_t rslt = BMI2_OK;

        struct bmi2_int_pin_config int_pin_cfg;
        int_pin_cfg.pin_type = BMI2_INT1;
        int_pin_cfg.int_latch = BMI2_INT_NON_LATCH;
        int_pin_cfg.pin_cfg[0].lvl = BMI2_INT_ACTIVE_HIGH;
        int_pin_cfg.pin_cfg[0].od = BMI2_INT_PUSH_PULL;
        int_pin_cfg.pin_cfg[0].output_en = BMI2_INT_OUTPUT_ENABLE;
        int_pin_cfg.pin_cfg[0].input_en = BMI2_INT_INPUT_DISABLE;

        uint8_t sens_list[2] = { BMI2_GYRO, BMI2_ACCEL };
        struct bmi2_sens_config sens_cfg[2];
        sens_cfg[0].type = BMI2_GYRO;
        sens_cfg[0].cfg.gyr.filter_perf = BMI2_PERF_OPT_MODE;
        sens_cfg[0].cfg.gyr.bwp = BMI2_GYR_OSR2_MODE;
        sens_cfg[0].cfg.gyr.odr = BMI2_GYR_ODR_200HZ;
        sens_cfg[0].cfg.gyr.range = GYRO_RANGE;
        sens_cfg[0].cfg.gyr.ois_range = BMI2_GYR_OIS_2000;
        sens_cfg[1].type = BMI2_ACCEL;
        sens_cfg[1].cfg.acc.filter_perf = BMI2_PERF_OPT_MODE;
        sens_cfg[1].cfg.acc.bwp = BMI2_ACC_OSR2_AVG2;
        sens_cfg[1].cfg.acc.odr = BMI2_ACC_ODR_200HZ;
        sens_cfg[1].cfg.acc.range = BMI2_ACC_RANGE_4G;

        rslt = bmi2_set_adv_power_save(BMI2_DISABLE, dev);
        if (rslt != BMI2_OK) return rslt;

        rslt = bmi2_set_int_pin_config(&int_pin_cfg, dev);
        if (rslt != BMI2_OK) return rslt;

        rslt = bmi2_map_data_int(BMI2_DRDY_INT, BMI2_INT1, dev);
        if (rslt != BMI2_OK) return rslt;

        rslt = bmi270_set_sensor_config(sens_cfg, 2, dev);
        if (rslt != BMI2_OK) return rslt;

        rslt = bmi270_sensor_enable(sens_list, 2, dev);
        return rslt;
    }

private:
    struct bmi2_dev* bmiDev;
};

static BenchBmi270 bmi(Wire1);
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

static inline int16_t decodeLeInt16(const uint8_t* p) {
    return static_cast<int16_t>(static_cast<uint16_t>(p[0]) | (static_cast<uint16_t>(p[1]) << 8));
}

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

static void readCurrent2xBosch(float& ax, float& ay, float& gz) {
    float az = 0.0f, gx = 0.0f, gy = 0.0f;
    bmi.readAcceleration(ax, ay, az);
    bmi.readGyroscope(gx, gy, gz);
    gz /= GYRO_SCALE;
    g_sink = az + gx + gy;
}

static void readSingleGetSensorData(float& ax, float& ay, float& gz) {
    struct bmi2_sens_data data;
    if (bmi2_get_sensor_data(&data, bmi.device()) == BMI2_OK) {
#ifdef TARGET_ARDUINO_NANO33BLE
        ax = -data.acc.y / INT16_TO_G;
        ay = -data.acc.x / INT16_TO_G;
#else
        ax = data.acc.x / INT16_TO_G;
        ay = data.acc.y / INT16_TO_G;
#endif
        gz = data.gyr.z / INT16_TO_DPS;
    }
}

static void readBurst12Bytes(float& ax, float& ay, float& gz) {
    uint8_t buf[BMI2_ACC_GYR_NUM_BYTES] = {0};
    if (bmi2_get_regs(BMI2_ACC_X_LSB_ADDR, buf, BMI2_ACC_GYR_NUM_BYTES, bmi.device()) == BMI2_OK) {
        const int16_t rawAccX = decodeLeInt16(&buf[0]);
        const int16_t rawAccY = decodeLeInt16(&buf[2]);
        const int16_t rawGyrZ = decodeLeInt16(&buf[10]);
#ifdef TARGET_ARDUINO_NANO33BLE
        ax = -rawAccY / INT16_TO_G;
        ay = -rawAccX / INT16_TO_G;
#else
        ax = rawAccX / INT16_TO_G;
        ay = rawAccY / INT16_TO_G;
#endif
        gz = rawGyrZ / INT16_TO_DPS;
    }
}

static void readMinimal4Plus2(float& ax, float& ay, float& gz) {
    uint8_t accBuf[4] = {0};
    uint8_t gyrBuf[2] = {0};
    struct bmi2_dev* dev = bmi.device();
    if (bmi2_get_regs(BMI2_ACC_X_LSB_ADDR, accBuf, 4, dev) == BMI2_OK &&
        bmi2_get_regs(BMI2_GYR_X_LSB_ADDR + 4, gyrBuf, 2, dev) == BMI2_OK) {
        const int16_t rawAccX = decodeLeInt16(&accBuf[0]);
        const int16_t rawAccY = decodeLeInt16(&accBuf[2]);
        const int16_t rawGyrZ = decodeLeInt16(&gyrBuf[0]);
#ifdef TARGET_ARDUINO_NANO33BLE
        ax = -rawAccY / INT16_TO_G;
        ay = -rawAccX / INT16_TO_G;
#else
        ax = rawAccX / INT16_TO_G;
        ay = rawAccY / INT16_TO_G;
#endif
        gz = rawGyrZ / INT16_TO_DPS;
    }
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

    if (bmi.begin() != 1) {
        Serial.println("Failed to initialize BMI270!");
        while (1) delay(1000);
    }

    Wire1.setClock(400000);
    delay(50);
    Serial.println("BMI270 Read Benchmark ready (Wire1 100 kHz vs 400 kHz, N=500)");
}

void loop() {
    Serial.println("--- 100 kHz ---");
    Wire1.setClock(100000);
    const BenchResult r1_100 = runBenchmark("1) 2x Bosch reads  ", readCurrent2xBosch);
    const BenchResult r2_100 = runBenchmark("2) 1x get_sens_data", readSingleGetSensorData);
    const BenchResult r3_100 = runBenchmark("3) 12-byte burst   ", readBurst12Bytes);
    const BenchResult r4_100 = runBenchmark("4) 4B+2B min reads ", readMinimal4Plus2);

    printResult(r1_100, r1_100.avgUs);
    printResult(r2_100, r1_100.avgUs);
    printResult(r3_100, r1_100.avgUs);
    printResult(r4_100, r1_100.avgUs);

    Serial.println("--- 400 kHz (speedup vs 100 kHz 2x Bosch baseline) ---");
    Wire1.setClock(400000);
    const BenchResult r1_400 = runBenchmark("1) 2x Bosch reads  ", readCurrent2xBosch);
    const BenchResult r2_400 = runBenchmark("2) 1x get_sens_data", readSingleGetSensorData);
    const BenchResult r3_400 = runBenchmark("3) 12-byte burst   ", readBurst12Bytes);
    const BenchResult r4_400 = runBenchmark("4) 4B+2B min reads ", readMinimal4Plus2);

    printResult(r1_400, r1_100.avgUs);
    printResult(r2_400, r1_100.avgUs);
    printResult(r3_400, r1_100.avgUs);
    printResult(r4_400, r1_100.avgUs);

    delay(3000);
}
