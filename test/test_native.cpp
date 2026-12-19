#include <cstdio>
#include <cstdlib>
#include <cmath>
#include <cstring>

#include "BMI160x_Platform.h"
#include "BMI160x_Registers.h"
#include "BMI160x_Types.h"
#include "BMI160x_Fusion.h"

static int g_failures = 0;

#define EXPECT_TRUE(cond)                                                              \
    do {                                                                               \
        if (!(cond)) {                                                                 \
            std::fprintf(stderr, "FAIL [%s:%d]: %s\n", __FILE__, __LINE__, #cond);     \
            ++g_failures;                                                              \
        }                                                                              \
    } while (0)

#define EXPECT_NEAR(actual, expected, tol)                                             \
    do {                                                                               \
        float _a = (actual);                                                           \
        float _e = (expected);                                                         \
        if (std::fabs(_a - _e) > (tol)) {                                              \
            std::fprintf(stderr, "FAIL [%s:%d]: %s = %.5f, expected %.5f (tol %.5f)\n",\
                         __FILE__, __LINE__, #actual, _a, _e, (tol));                  \
            ++g_failures;                                                              \
        }                                                                              \
    } while (0)

static void testUnpackInt16LE() {
    using BMI160xTypes::unpackInt16LE;
    EXPECT_TRUE(unpackInt16LE(0x00, 0x00) == 0);
    EXPECT_TRUE(unpackInt16LE(0x01, 0x00) == 1);
    EXPECT_TRUE(unpackInt16LE(0xFF, 0x7F) == 32767);
    EXPECT_TRUE(unpackInt16LE(0xFF, 0xFF) == -1);
    EXPECT_TRUE(unpackInt16LE(0x00, 0x80) == -32768);
    EXPECT_TRUE(unpackInt16LE(0x00, 0x40) == 16384); // +1.0g at ±2g
}

static void testScalesAndRemap() {
    using namespace BMI160xTypes;
    EXPECT_NEAR(accelScaleFor(AccelRange::G_2),  16384.0f, 1e-4f);
    EXPECT_NEAR(accelScaleFor(AccelRange::G_4),   8192.0f, 1e-4f);
    EXPECT_NEAR(accelScaleFor(AccelRange::G_8),   4096.0f, 1e-4f);
    EXPECT_NEAR(accelScaleFor(AccelRange::G_16),  2048.0f, 1e-4f);

    EXPECT_NEAR(gyroScaleFor(GyroRange::DPS_125),  262.4f, 1e-4f);
    EXPECT_NEAR(gyroScaleFor(GyroRange::DPS_250),  131.2f, 1e-4f);
    EXPECT_NEAR(gyroScaleFor(GyroRange::DPS_500),   65.6f, 1e-4f);
    EXPECT_NEAR(gyroScaleFor(GyroRange::DPS_1000),  32.8f, 1e-4f);
    EXPECT_NEAR(gyroScaleFor(GyroRange::DPS_2000),  16.4f, 1e-4f);

    EXPECT_NEAR(remapAxisValue(Axis::POS_X, 1.0f, 2.0f, 3.0f),  1.0f, 1e-6f);
    EXPECT_NEAR(remapAxisValue(Axis::NEG_X, 1.0f, 2.0f, 3.0f), -1.0f, 1e-6f);
    EXPECT_NEAR(remapAxisValue(Axis::POS_Y, 1.0f, 2.0f, 3.0f),  2.0f, 1e-6f);
    EXPECT_NEAR(remapAxisValue(Axis::NEG_Y, 1.0f, 2.0f, 3.0f), -2.0f, 1e-6f);
    EXPECT_NEAR(remapAxisValue(Axis::POS_Z, 1.0f, 2.0f, 3.0f),  3.0f, 1e-6f);
    EXPECT_NEAR(remapAxisValue(Axis::NEG_Z, 1.0f, 2.0f, 3.0f), -3.0f, 1e-6f);

    EXPECT_TRUE(std::strcmp(errorToString(Error::NONE), "OK") == 0);
    EXPECT_TRUE(std::strlen(errorToString(Error::CHIP_NOT_FOUND)) > 0);
}

static void testDefaultFusionIsComplementary() {
    BMI160xFusion f;
    EXPECT_TRUE(f.getMode() == BMI160xTypes::FusionMode::COMPLEMENTARY);
}

static void testGravityAlignmentAndConvergence() {
    // 30 deg nose-up pitch: ax = -sin(30) = -0.5, ay = 0, az = cos(30) = 0.8660254
    const float ax = -0.5f;
    const float ay =  0.0f;
    const float az =  0.8660254f;

    // 1. Complementary alignment & steady state
    BMI160xFusion comp;
    EXPECT_TRUE(comp.alignToGravity(ax, ay, az));
    auto o = comp.getOrientation();
    EXPECT_NEAR(o.pitch, 30.0f, 0.05f);
    EXPECT_NEAR(o.roll,   0.0f, 0.05f);
    EXPECT_NEAR(o.yaw,    0.0f, 0.05f);
    const float qnorm_c = sqrtf(o.qw*o.qw + o.qx*o.qx + o.qy*o.qy + o.qz*o.qz);
    EXPECT_NEAR(qnorm_c, 1.0f, 1e-4f);

    // 2. Madgwick convergence from flat [1,0,0,0] toward 30 deg pitch
    BMI160xFusion madg;
    madg.setMode(BMI160xTypes::FusionMode::MADGWICK);
    for (int i = 0; i < 400; ++i) {
        o = madg.update(ax, ay, az, 0.0f, 0.0f, 0.0f, 0.01f);
    }
    EXPECT_NEAR(o.pitch, 30.0f, 0.5f);
    EXPECT_NEAR(o.roll,   0.0f, 0.5f);
    const float qnorm_m = sqrtf(o.qw*o.qw + o.qx*o.qx + o.qy*o.qy + o.qz*o.qz);
    EXPECT_NEAR(qnorm_m, 1.0f, 1e-4f);
}

static void testZUPTPreventsStaticYawDrift() {
    BMI160xFusion f;
    f.setZUPT(true, 0.35f);
    // Tiny 0.20 dps gyro noise while stationary at 1.0g
    BMI160xTypes::Orientation o;
    for (int i = 0; i < 500; ++i) {
        o = f.update(0.0f, 0.0f, 1.0f, 0.1f, -0.1f, 0.20f, 0.01f);
    }
    EXPECT_NEAR(o.yaw, 0.0f, 1e-4f);

    // Disable ZUPT -> 0.20 dps over 5.0 s should integrate to ~1.0 deg yaw
    f.reset();
    f.setZUPT(false);
    for (int i = 0; i < 500; ++i) {
        o = f.update(0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.20f, 0.01f);
    }
    EXPECT_NEAR(o.yaw, 1.0f, 0.05f);
}

static void testDynamicAccelRejectionIgnoresShock() {
    BMI160xFusion f;
    f.setDynamicAccelRejection(true);
    f.alignToGravity(0.0f, 0.0f, 1.0f);

    // Apply a 2.5g lateral shock with zero gyro rate -> pitch should remain 0.0 deg
    BMI160xTypes::Orientation o;
    for (int i = 0; i < 50; ++i) {
        o = f.update(2.5f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f, 0.01f);
    }
    EXPECT_NEAR(o.pitch, 0.0f, 0.05f);
}

static void testTareInvertAndRadians() {
    BMI160xFusion f;
    f.alignToGravity(-0.5f, 0.0f, 0.8660254f); // +30 deg pitch
    f.tare();
    auto o = f.getOrientation();
    EXPECT_NEAR(o.pitch, 0.0f, 0.05f);

    // Invert pitch while tared -> tared angle remains 0, raw stays +30
    f.invertPitch(true);
    o = f.getOrientation();
    EXPECT_NEAR(o.pitch, 0.0f, 0.05f);

    float rp = 0.0f, rr = 0.0f, ry = 0.0f;
    f.getRawOrientation(rp, rr, ry);
    EXPECT_NEAR(rp, 30.0f, 0.05f);

    // Reset tare & switch to radians -> inverted +30 deg = -pi/6 rad
    f.resetTare();
    f.setAngleUnit(BMI160xTypes::AngleUnit::RADIANS);
    o = f.getOrientation();
    EXPECT_NEAR(o.pitch, -30.0f * BMI160xPlatform::DEG_TO_RAD_F, 0.002f);
}

static void testMicrosRolloverHandling() {
    BMI160xFusion f;
    f.setZUPT(false);

    // Seed timestamp 10 ms before 32-bit wraparound
    const uint32_t t0 = 0xFFFFD8F0u; // 10,000 us before 0xFFFFFFFF + 1
    const uint32_t t1 = 0x00000000u; // Wrapped cleanly by exactly 10,000 us (0.01 s)
    const uint32_t t2 = 0x00002710u; // +10,000 us (0.01 s)

    f.updateWithTimestamp(0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 90.0f, t0); // seeds timestamp
    auto o1 = f.updateWithTimestamp(0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 90.0f, t1);
    auto o2 = f.updateWithTimestamp(0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 90.0f, t2);

    EXPECT_NEAR(o1.yaw, 0.9f, 0.05f); // 90 deg/s * 0.01 s
    EXPECT_NEAR(o2.yaw, 1.8f, 0.05f); // 90 deg/s * 0.02 s
}

static void testComplementaryRollWraparound() {
    BMI160xFusion f;
    f.setZUPT(false);
    f.setDynamicAccelRejection(false);
    f.setComplementaryAlpha(0.98f);

    // Rotate continuously around X at +180 deg/s for 2.5 s (450 deg = +90 deg wrapped)
    BMI160xTypes::Orientation o;
    for (int i = 0; i < 250; ++i) {
        const float angle_rad = static_cast<float>(i + 1) * 0.01f * 180.0f * BMI160xPlatform::DEG_TO_RAD_F;
        const float ay = sinf(angle_rad);
        const float az = cosf(angle_rad);
        o = f.update(0.0f, ay, az, 180.0f, 0.0f, 0.0f, 0.01f);
        EXPECT_TRUE(o.roll >= -180.001f && o.roll <= 180.001f);
    }
    EXPECT_NEAR(o.roll, 90.0f, 2.0f);
}

static void testTareRoundtripAndSpiBitmasks() {
    using namespace BMI160xRegisters;
    using namespace BMI160xTypes;

    // SPI read/write bitmasks
    EXPECT_TRUE(static_cast<uint8_t>(REG_CHIP_ID | SPI_READ_BIT) == 0x80);
    EXPECT_TRUE(static_cast<uint8_t>(REG_DATA_GYRO | SPI_READ_BIT) == 0x8C);
    EXPECT_TRUE(static_cast<uint8_t>(REG_CMD & SPI_WRITE_MASK) == 0x7E);
    EXPECT_TRUE(static_cast<uint8_t>(REG_SPI_WAKE_DUMMY | SPI_READ_BIT) == 0xFF);

    // Temperature conversion formula
    EXPECT_NEAR(TEMP_OFFSET_C + (static_cast<float>(0) * TEMP_LSB_TO_C), 23.0f, 1e-5f);
    EXPECT_NEAR(TEMP_OFFSET_C + (static_cast<float>(512) * TEMP_LSB_TO_C), 24.0f, 1e-5f);
    EXPECT_NEAR(TEMP_OFFSET_C + (static_cast<float>(-512) * TEMP_LSB_TO_C), 22.0f, 1e-5f);
    EXPECT_TRUE(unpackInt16LE(0x00, 0x80) == TEMP_INVALID_RAW);

    // setTare / getTare roundtrip in radians
    BMI160xFusion f;
    f.setAngleUnit(AngleUnit::RADIANS);
    f.setTare(0.5f, -0.25f, 1.0f);
    float tp = 0.0f, tr = 0.0f, ty = 0.0f;
    f.getTare(tp, tr, ty);
    EXPECT_NEAR(tp,  0.5f,  1e-4f);
    EXPECT_NEAR(tr, -0.25f, 1e-4f);
    EXPECT_NEAR(ty,  1.0f,  1e-4f);
}

int main() {
    testUnpackInt16LE();
    testScalesAndRemap();
    testDefaultFusionIsComplementary();
    testGravityAlignmentAndConvergence();
    testZUPTPreventsStaticYawDrift();
    testDynamicAccelRejectionIgnoresShock();
    testTareInvertAndRadians();
    testMicrosRolloverHandling();
    testComplementaryRollWraparound();
    testTareRoundtripAndSpiBitmasks();

    if (g_failures == 0) {
        std::printf("ALL BMI160x NATIVE TESTS PASSED!\n");
        return 0;
    }
    std::fprintf(stderr, "TOTAL FAILURES: %d\n", g_failures);
    return 1;
}
