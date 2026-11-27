#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <math.h>
#include <deque>

extern "C" {
#include "platform.h"
#include "build/debug.h"
#include "pg/pg_ids.h"

#include "common/maths.h"
#include "common/vector.h"

#include "drivers/time.h"

#include "fc/runtime_config.h"

#include "flight/imu.h"
#include "flight/position.h"
#include "flight/position_estimator.h"

#include "io/gps.h"
#include "io/micovio.h"
#include "pg/autopilot.h"
#include "pg/pos_hold.h"

#include "sensors/acceleration.h"
#include "sensors/barometer.h"
#include "sensors/rangefinder.h"
#include "sensors/sensors.h"

PG_REGISTER(autopilotConfig_t, autopilotConfig, PG_AUTOPILOT, 0);
PG_REGISTER(positionConfig_t, positionConfig, PG_POSITION, 0);
}

#include "gtest/gtest.h"

extern "C" {
uint8_t armingFlags = 0;
uint8_t stateFlags = 0;
uint16_t flightModeFlags = 0;
uint8_t debugMode = 0;
int16_t debug[DEBUG16_VALUE_COUNT];

acc_t acc;
matrix33_t rMat;
gpsSolutionData_t gpsSol;

static uint32_t enabledSensors = 0;
static bool rfHealthy = false;
static float rfAltCm = 0.0f;
static const timeUs_t *rfSampleTime = nullptr;
static float baroAltCm = 0.0f;
static timeUs_t fakeMicros = 0;

bool sensors(uint32_t mask) { return (enabledSensors & mask) != 0; }
bool rangefinderIsHealthy(void) { return rfHealthy; }
int32_t rangefinderGetLatestAltitude(void) { return lrintf(rfAltCm); }
const timeUs_t *rangefinderGetLatestSampleTimeUs(void) { return rfSampleTime; }
float getBaroAltitude(void) { return baroAltCm; }

timeUs_t micros(void) { return fakeMicros; }

static std::deque<micoVioHorizontal_t> visionFrames;
static micoVioHorizontal_t latestVision;
static micoVioHorizontalStatus_e visionStatus;

micoVioHorizontalStatus_e micoVioGetHorizontal(timeUs_t, const micoVioHorizontal_t **sample)
{
    *sample = &latestVision;
    return visionStatus;
}

bool micoVioPopHorizontal(micoVioHorizontal_t *out)
{
    if (visionFrames.empty()) {
        return false;
    }
    *out = visionFrames.front();
    visionFrames.pop_front();
    return true;
}

bool gpsHasNewData(uint16_t *gpsStamp)
{
    (*gpsStamp)++;
    return true;
}

void GPS_distance2d(const gpsLocation_t *from, const gpsLocation_t *to, vector2_t *dest)
{
    // Simplified (no Earth-scale projection): return integer-unit deltas so sign tests work.
    dest->x = (float)(to->lon - from->lon);
    dest->y = (float)(to->lat - from->lat);
}
}

static void stepEstimator(unsigned count = 1)
{
    for (unsigned i = 0; i < count; i++) {
        fakeMicros += 10000; // 100 Hz
        positionEstimatorUpdate();
    }
}

class PositionEstimatorTest : public ::testing::Test {
protected:
    void SetUp() override
    {
        memset(&acc, 0, sizeof(acc));
        memset(&rMat, 0, sizeof(rMat));
        memset(&gpsSol, 0, sizeof(gpsSol));
        memset(debug, 0, sizeof(debug));

        // Identity rotation and 1G reciprocal scale so zero accel stays zero.
        rMat.m[NWU_N][X] = 1.0f;
        rMat.m[NWU_W][Y] = 1.0f;
        rMat.m[NWU_U][Z] = 1.0f;
        acc.dev.acc_1G_rec = 1.0f;
        acc.accADC.z = 1.0f;

        enabledSensors = SENSOR_GPS | SENSOR_BARO | SENSOR_RANGEFINDER;
        rfHealthy = true;
        rfSampleTime = nullptr;
        rfAltCm = 100.0f;
        baroAltCm = 100.0f;
        gpsSol.llh.altCm = 100.0f;
        gpsSol.dop.pdop = 100; // pDOP 1.0

        visionFrames.clear();
        latestVision = {};
        visionStatus = MICOVIO_HORIZONTAL_NO_DATA;
        flightModeFlags = 0;
        posHoldConfigMutable()->positionSource = POSHOLD_SOURCE_GPS_ONLY;
        autopilotConfigMutable()->positionA = 30;
        stateFlags = GPS_FIX;
        armingFlags = ARMED;
        fakeMicros = 0;

        positionConfigMutable()->altitude_source = ALTITUDE_SOURCE_RANGEFINDER_PREFER;
        positionConfigMutable()->altitude_prefer_baro = 100;
        positionConfigMutable()->rangefinder_max_range_cm = 400;

        positionEstimatorInit();
    }
};

TEST_F(PositionEstimatorTest, RangefinderOnlyUsesFreshInRangeMeasurements)
{
    positionConfigMutable()->altitude_source = ALTITUDE_SOURCE_RANGEFINDER_ONLY;
    timeUs_t receivedAtUs = 10000;
    rfSampleTime = &receivedAtUs;
    stepEstimator();
    ASSERT_TRUE(positionEstimatorIsValidZ());
    const float baseline = positionEstimatorGetAltitudeCm();

    // A busy estimator and healthy barometer/GPS cannot refresh or replace this Z observation.
    rfAltCm = 180.0f;
    baroAltCm += 1000;
    gpsSol.llh.altCm += 1000;
    stepEstimator(49);
    EXPECT_TRUE(positionEstimatorIsValidZ());
    EXPECT_NEAR(baseline, positionEstimatorGetAltitudeCm(), 0.01f);
    stepEstimator();
    EXPECT_FALSE(positionEstimatorIsValidZ());

    // A responding device can still report a distance outside the configured fusion range.
    receivedAtUs = fakeMicros;
    rfAltCm = 401.0f;
    stepEstimator();
    EXPECT_FALSE(positionEstimatorIsValidZ());

    acc.accADC.z = 1.5f;
    stepEstimator(80); // The inertial-only prediction accumulates both height and speed.
    acc.accADC.z = 1.0f;
    receivedAtUs = fakeMicros;
    rfAltCm = 180.0f;
    stepEstimator();
    EXPECT_TRUE(positionEstimatorIsValidZ());
    EXPECT_FLOAT_EQ(80.0f, positionEstimatorGetAltitudeCm());
    EXPECT_FLOAT_EQ(0.0f, positionEstimatorGetAltitudeDerivative());
}

TEST_F(PositionEstimatorTest, RangefinderPreferFallsBackAndRecovers)
{
    // Establish offsets/baseline near zero.
    stepEstimator(10);
    const float baseline = positionEstimatorGetAltitudeCm();

    // Rangefinder unavailable: fallback should use baro/GPS updates.
    rfHealthy = false;
    baroAltCm = 150.0f;
    gpsSol.llh.altCm = 150.0f;
    stepEstimator(40);
    const float fallbackAltitude = positionEstimatorGetAltitudeCm();
    EXPECT_GT(fallbackAltitude, baseline + 10.0f);

    // Rangefinder becomes available again at a lower relative altitude.
    rfHealthy = true;
    rfAltCm = 120.0f; // +20cm relative to RF offset baseline
    stepEstimator(40);
    const float recoveredAltitude = positionEstimatorGetAltitudeCm();

    // In RANGEFINDER_PREFER, recovered altitude should be pulled down toward RF value.
    EXPECT_LT(recoveredAltitude, fallbackAltitude - 5.0f);
    EXPECT_TRUE(positionEstimatorIsValidZ());
}

// Regression test: GPS_distance2d must be called as (arm, current) so that a craft
// East of the arm position produces a positive kfEast (East) position estimate.
// The bug had the arguments reversed — (current, arm) — giving a negative East estimate.
TEST_F(PositionEstimatorTest, GPSPositionEastOfArmIsPositive)
{
    // Run a couple of steps so the arm location is captured from the initial gpsSol (lon=0).
    stepEstimator(2);

    // Place the craft East of the arm (positive longitude delta).
    gpsSol.llh.lon = 100000;

    // Let the Kalman filter converge toward the GPS position measurement.
    stepEstimator(30);

    // position is ENU; index by ENU_E so "East" is explicit rather than ".x".
    EXPECT_GT(positionEstimatorGetEstimate()->position.v[ENU_E], 0.0f);
}

// Build rMat from roll/pitch/yaw using the exact quaternion + rotation-matrix
// formulas from imu.c (imuComputeQuaternionFromRPY + imuComputeRotationMatrix),
// so the matrix carries the firmware's body->earth NWU (North-West-Up) convention.
// Yaw follows the attitude/compass convention: 0 = North, +90 = East increases the
// reported heading, so a craft heading East is built with yawDeg = -90.
static void setRMatFromEuler(float rollDeg, float pitchDeg, float yawDeg)
{
    const float hr = DEGREES_TO_RADIANS(rollDeg) * 0.5f;
    const float hp = DEGREES_TO_RADIANS(pitchDeg) * 0.5f;
    const float hy = DEGREES_TO_RADIANS(yawDeg) * 0.5f;

    const float cr = cosf(hr), sr = sinf(hr);
    const float cp = cosf(hp), sp = sinf(hp);
    const float cy = cosf(hy), sy = sinf(hy);

    const float q0 = cr * cp * cy + sr * sp * sy;
    const float q1 = sr * cp * cy - cr * sp * sy;
    const float q2 = cr * sp * cy + sr * cp * sy;
    const float q3 = cr * cp * sy - sr * sp * cy;

    const float xx = q1 * q1, yy = q2 * q2, zz = q3 * q3;
    const float xy = q1 * q2, xz = q1 * q3, yz = q2 * q3;
    const float wx = q0 * q1, wy = q0 * q2, wz = q0 * q3;

    rMat.m[NWU_N][X] = 1.0f - 2.0f * yy - 2.0f * zz;
    rMat.m[NWU_N][Y] = 2.0f * (xy - wz);
    rMat.m[NWU_N][Z] = 2.0f * (xz + wy);
    rMat.m[NWU_W][X] = 2.0f * (xy + wz);
    rMat.m[NWU_W][Y] = 1.0f - 2.0f * xx - 2.0f * zz;
    rMat.m[NWU_W][Z] = 2.0f * (yz - wx);
    rMat.m[NWU_U][X] = 2.0f * (xz - wy);
    rMat.m[NWU_U][Y] = 2.0f * (yz + wx);
    rMat.m[NWU_U][Z] = 1.0f - 2.0f * xx - 2.0f * yy;
}

// Regression test for the East-West / magnitude bug discussed in #15321 and #15339.
// getLinearAccelENU must use matrixVectorMul (body->earth NWU) with East = -West;
// the previously-used matrixTrnVectorMul applied the inverse rotation, giving the
// wrong magnitude and a spurious North term.
//
// Scenario: heading East, 30 deg right roll, 0.5 g of forward (East) thrust.
// Gravity projects onto body Y and Z because of the roll, so accBF = (0.5, 0.5, 0.866).
// In the correct NWU formulation the gravity cross-terms cancel exactly, leaving
// the full 0.5 g of thrust on East and nothing on North or Up.
TEST_F(PositionEstimatorTest, EastThrustProducesEastAccelENU)
{
    constexpr float GRAVITY_CMSS = 980.665f;

    // rMat produced via imuComputeRotationMatrix's convention for heading East + 30 deg roll.
    setRMatFromEuler(30.0f, 0.0f, -90.0f);

    // Forward (East) thrust of 0.5 g; gravity projects onto body Y and Z due to the roll.
    acc.dev.acc_1G_rec = 1.0f;
    acc.accADC.x = 0.5f;
    acc.accADC.y = 0.5f;    // sin(30) * 1g
    acc.accADC.z = 0.866f;  // cos(30) * 1g

    float accelEast, accelNorth, accelUp;
    getLinearAccelENU(&accelEast, &accelNorth, &accelUp);

    EXPECT_NEAR(accelEast,  0.5f * GRAVITY_CMSS, 0.01f * GRAVITY_CMSS);
    EXPECT_NEAR(accelNorth, 0.0f,                0.01f * GRAVITY_CMSS);
    EXPECT_NEAR(accelUp,    0.0f,                0.01f * GRAVITY_CMSS);
}

// Integration counterpart: with the same attitude/thrust, the IMU prediction alone
// (GPS held at the origin) must drive a positive East velocity estimate.
TEST_F(PositionEstimatorTest, EastThrustProducesPositiveEastVelocity)
{
    // Run a couple of steps so XY fusion is established with the arm at origin.
    stepEstimator(2);

    setRMatFromEuler(30.0f, 0.0f, -90.0f);

    acc.accADC.x = 0.5f;
    acc.accADC.y = 0.5f;    // sin(30) * 1g
    acc.accADC.z = 0.866f;  // cos(30) * 1g

    // GPS position and velocity remain zero so any non-zero velocity estimate is
    // driven purely by the IMU prediction.
    stepEstimator(100);

    // velocity is ENU; index by ENU_E so "East" is explicit rather than ".x".
    EXPECT_GT(positionEstimatorGetEstimate()->velocity.v[ENU_E], 0.0f);
}


class MicoVioEstimatorTest : public PositionEstimatorTest {
protected:
    void SetUp() override
    {
        PositionEstimatorTest::SetUp();
        posHoldConfigMutable()->positionSource = POSHOLD_SOURCE_MICOVIO;
        acc.isAccelUpdatedAtLeastOnce = true;
        // Keep GPS valid and grossly inconsistent, so accidental cross-frame fusion is visible.
        gpsSol.velned.velE = 2000;
        latestVision.eastCm = 17.0f;
        latestVision.northCm = -23.0f;
        latestVision.eastVelocityCms = NAN;
        latestVision.northVelocityCms = 9000.0f;
        visionStatus = MICOVIO_HORIZONTAL_VALID;
    }

    void tick(bool newFrame = true)
    {
        fakeMicros += 10000;
        if (newFrame) {
            latestVision.receivedAtUs = fakeMicros;
            latestVision.sequence++;
            visionFrames.push_back(latestVision);
        }
        positionEstimatorUpdate();
    }

    void settle()
    {
        for (unsigned i = 0; i < 200; i++) {
            tick();
        }
        ASSERT_TRUE(positionEstimatorIsValidXY());
    }
};

TEST_F(MicoVioEstimatorTest, CorrectsSharedPositionAndVelocityOncePerDelayedPose)
{
    settle();
    const auto *estimate = positionEstimatorGetEstimate();
    EXPECT_NEAR(estimate->position.x, 17, 0.01f);
    EXPECT_NEAR(estimate->velocity.y, 0, 0.01f);

    latestVision.eastCm += 5.07f;
    tick();
    const float correctedVelocity = estimate->velocity.x;
    const float correctedPosition = estimate->position.x;
    EXPECT_GT(correctedVelocity, 0.0f);
    EXPECT_LT(correctedVelocity, 5.07f / 0.02f);
    EXPECT_GT(correctedPosition, 17.0f);
    EXPECT_LT(correctedPosition, latestVision.eastCm);
    for (int i = 0; i < 3; ++i) {
        tick(false);
    }
    EXPECT_NEAR(estimate->velocity.x, correctedVelocity, 0.002f);
    EXPECT_NEAR(estimate->position.x, correctedPosition + 0.03f * correctedVelocity, 0.005f);
    EXPECT_NEAR(estimate->velocity.y, 0, 0.01f);
}

TEST_F(MicoVioEstimatorTest, AppliesEachPoseAtItsTimestampAndPredictsToNowWithImu)
{
    latestVision.yawDeciDegrees = 900; // FC north is east in the VIO reference.
    settle();
    const float dt = 0.01f;
    const float acceleration = 120.0f;
    acc.accADC.x = acceleration / 980.665f;

    for (unsigned i = 1; i <= 150; ++i) {
        // New position still describes the craft 50 ms ago.
        const float observedTime = fmaxf(0.0f, i * dt - 0.05f);
        latestVision.eastCm = 17.0f + 0.5f * acceleration * observedTime * observedTime;
        tick();
    }
    const auto *estimate = positionEstimatorGetEstimate();
    EXPECT_NEAR(estimate->position.x, 17.0f + 0.5f * acceleration * 1.5f * 1.5f, 0.5f);
    EXPECT_NEAR(estimate->velocity.x, acceleration * 1.5f, 0.6f);
    EXPECT_NEAR(estimate->velocity.y, 0.0f, 0.02f);
}

TEST_F(MicoVioEstimatorTest, ResetsLocalHistoryAcrossEpochsImuGapsAndClockWrap)
{
    fakeMicros = UINT32_MAX - 160000;
    settle();
    latestVision.referenceEpoch++;
    latestVision.eastCm += 1000;
    tick();
    EXPECT_FALSE(positionEstimatorIsValidXY());
    settle();
    EXPECT_NEAR(positionEstimatorGetEstimate()->position.x, latestVision.eastCm, 0.01f);
    EXPECT_NEAR(positionEstimatorGetEstimate()->velocity.x, 0.0f, 0.01f);
    fakeMicros += 400000;
    tick();
    EXPECT_FALSE(positionEstimatorIsValidXY());
    settle();
    visionStatus = MICOVIO_HORIZONTAL_BAD_QUALITY;
    tick(false);
    EXPECT_FALSE(positionEstimatorIsValidXY());
}

TEST_F(MicoVioEstimatorTest, UsesVisualYawAndInertialYawChangeAcrossNorth)
{
    setRMatFromEuler(0, 0, -176);
    latestVision.yawDeciDegrees = 1790;
    settle();
    for (int i = 1; i <= 5; ++i) {
        setRMatFromEuler(0, 0, -(176.0f + 2.0f * i));
        tick();
    }
    float yaw;
    int age;
    uint32_t epoch;
    ASSERT_TRUE(positionEstimatorGetMicoVio(fakeMicros, &yaw, &age, &epoch));
    EXPECT_EQ(age, 50);
    EXPECT_NEAR(remainderf(yaw - 1890, 3600), 0, 1);
}

TEST_F(MicoVioEstimatorTest, KeepsTheVisualReferenceOutOfGpsRescue)
{
    settle();
    gpsLocation_t origin;
    ASSERT_TRUE(positionEstimatorGetGpsOrigin(&origin));
    const auto *geo = positionEstimatorGetNavigationEstimate();
    ASSERT_TRUE(geo->isValidXY);
    ASSERT_GT(geo->velocity.x, 100.0f);
    EXPECT_NEAR(positionEstimatorGetEstimate()->velocity.x, 0.0f, 0.01f);
    // The navigation task can run immediately after the mode flag changes.
    for (const auto mode : {GPS_RESCUE_MODE, AUTOPILOT_MODE}) {
        flightModeFlags = mode;
        EXPECT_TRUE(positionEstimatorGetGpsOrigin(&origin));
        ASSERT_TRUE(positionEstimatorGetEstimate()->isValidXY);
        EXPECT_FLOAT_EQ(positionEstimatorGetEstimate()->velocity.x, geo->velocity.x);
        float yaw;
        int age;
        uint32_t epoch;
        EXPECT_FALSE(positionEstimatorGetMicoVio(fakeMicros, &yaw, &age, &epoch));
        tick();
        flightModeFlags = 0;
        ASSERT_TRUE(positionEstimatorGetEstimate()->isValidXY);
        EXPECT_NEAR(positionEstimatorGetEstimate()->position.x, latestVision.eastCm, 0.01f);
    }
}
