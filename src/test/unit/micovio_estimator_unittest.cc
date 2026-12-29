/*
 * This file is part of Betaflight.
 *
 * Betaflight is free software. You can redistribute this software
 * and/or modify this software under the terms of the GNU General
 * Public License as published by the Free Software Foundation,
 * either version 3 of the License, or (at your option) any later
 * version.
 *
 * Betaflight is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 *
 * See the GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public
 * License along with this software.
 *
 * If not, see <http://www.gnu.org/licenses/>.
 */

#include <cmath>
#include <cstdint>
#include <cstring>

extern "C" {
#include "platform.h"
#include "build/debug.h"
#include "common/maths.h"
#include "common/vector.h"
#include "fc/runtime_config.h"
#include "flight/imu.h"
#include "flight/position.h"
#include "flight/position_estimator.h"
#include "flight/micovio_estimator.h"
#include "io/gps.h"
#include "io/micovio.h"
#include "pg/pg_ids.h"
#include "sensors/acceleration.h"
#include "sensors/barometer.h"
#include "sensors/gyro.h"
#include "sensors/rangefinder.h"
#include "sensors/sensors.h"
#include "telemetry/mavlink_lib.h"

PG_REGISTER(positionConfig_t, positionConfig, PG_POSITION, 0);
PG_REGISTER(gyroConfig_t, gyroConfig, PG_GYRO_CONFIG, 0);

uint8_t armingFlags = 0;
uint8_t stateFlags = 0;
uint16_t flightModeFlags = 0;
uint8_t debugMode = 0;
int16_t debug[DEBUG16_VALUE_COUNT];
uint8_t detectedSensors[SENSOR_INDEX_COUNT];
acc_t acc;
matrix33_t rMat;
attitudeEulerAngles_t attitude;

static uint32_t stubEnabledSensors = 0;
static bool stubRfHealthy = false;
static float stubRfAltCm = 0.0f;
static timeUs_t stubRfSampleTimeUs = 0;
static timeDelta_t stubRfSampleIntervalUs = 20000;
static float stubBaroAltCm = 0.0f;
static timeUs_t stubMicros = 0;

bool sensors(uint32_t mask) { return (stubEnabledSensors & mask) != 0; }
bool rangefinderIsHealthy(void) { return stubRfHealthy; }
int32_t rangefinderGetLatestAltitude(void) { return lrintf(stubRfAltCm); }
float rangefinderGetLatestAltitudeFloat(void) { return stubRfAltCm; }
timeUs_t rangefinderGetLatestSampleTimeUs(void) { return stubRfSampleTimeUs; }
timeDelta_t rangefinderGetSampleIntervalUs(void) { return stubRfSampleIntervalUs; }
float getBaroAltitude(void) { return stubBaroAltCm; }
timeUs_t getBaroLatestSampleTimeUs(void) { return stubMicros; }
timeDelta_t getBaroSampleIntervalUs(void) { return 20000; }
bool imuIsHeadingValid(void) { return false; }
timeUs_t micros(void) { return stubMicros; }

gpsSolutionData_t gpsSol;
bool gpsHasNewData(uint16_t *gpsStamp) { (void)gpsStamp; return false; }
float getGpsDataFrequencyHz(void) { return 0.0f; }
void GPS_distance2d(const gpsLocation_t *from, const gpsLocation_t *to, vector2_t *dest)
{
    (void)from;
    (void)to;
    dest->x = 0.0f;
    dest->y = 0.0f;
}
}

#include "gtest/gtest.h"

namespace {

void feedMavlinkMessage(const mavlink_message_t &msg, timeUs_t rxTimeUs)
{
    uint8_t buf[MAVLINK_MAX_PACKET_LEN];
    const uint16_t len = mavlink_msg_to_send_buffer(buf, &msg);
    for (uint16_t i = 0; i < len; i++) {
        micoVioReceiveByte(buf[i], rxTimeUs);
    }
    micoVioUpdate(rxTimeUs);
}

void sendDistancePacket(timeUs_t rxUs, uint32_t bootMs, uint16_t distCm, uint8_t quality = 100,
                        uint8_t id = 0, uint8_t orientation = MAV_SENSOR_ROTATION_PITCH_270)
{
    mavlink_message_t msg;
    const float q[4] = {1.0f, 0.0f, 0.0f, 0.0f};
    mavlink_msg_distance_sensor_pack(
        1, MAV_COMP_ID_VISUAL_INERTIAL_ODOMETRY, &msg,
        bootMs, 2, 1200, distCm, MAV_DISTANCE_SENSOR_LASER, id, orientation,
        0, 0.0f, 0.0f, q, quality);
    feedMavlinkMessage(msg, rxUs);
}

void sendOdometryPacket(timeUs_t rxUs, uint64_t sensorUs, float xM, float yM, float zM,
                        float yawDeg, int8_t quality = 100, uint8_t resetCounter = 0,
                        float poseCovM2 = 0.0015f)
{
    mavlink_message_t msg;
    const float halfYaw = 0.5f * yawDeg * (M_PIf / 180.0f);
    const float q[4] = {cosf(halfYaw), 0.0f, 0.0f, sinf(halfYaw)};
    float poseCov[21] = {};
    poseCov[0] = poseCovM2;
    poseCov[6] = poseCovM2;
    float velCov[21] = {};
    mavlink_msg_odometry_pack(
        1, MAV_COMP_ID_VISUAL_INERTIAL_ODOMETRY, &msg,
        sensorUs, MAV_FRAME_LOCAL_FRD, MAV_FRAME_BODY_FRD,
        xM, yM, zM, q, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f,
        poseCov, velCov, resetCounter, MAV_ESTIMATOR_TYPE_VIO, quality);
    feedMavlinkMessage(msg, rxUs);
}

class MicoVioEstimatorTest : public ::testing::Test {
protected:
    void SetUp() override
    {
        micoVioInit();
        micoVioEstimatorInit();
    }
};

TEST_F(MicoVioEstimatorTest, ParsesDistanceAndFiltersInvalidDuplicateAndStale)
{
    uint16_t dist = 0;
    uint16_t maxRange = 0;
    timeUs_t ts = 0;

    sendDistancePacket(100000, 100, 123, 95);
    EXPECT_EQ(micoVioReadRange(100500, &dist, &maxRange, &ts), MICOVIO_RANGE_VALID);
    EXPECT_EQ(dist, 123);
    EXPECT_EQ(maxRange, 1200);
    EXPECT_EQ(ts, 100000u);

    // Second read without new packet returns NO_UPDATE.
    EXPECT_EQ(micoVioReadRange(101000, &dist, &maxRange, &ts), MICOVIO_RANGE_NO_UPDATE);

    // Duplicate time_boot_ms is ignored.
    sendDistancePacket(120000, 100, 130, 95);
    EXPECT_EQ(micoVioReadRange(120500, &dist, &maxRange, &ts), MICOVIO_RANGE_NO_UPDATE);

    // Quality == 1 denotes invalid range.
    sendDistancePacket(140000, 140, 130, 1);
    EXPECT_EQ(micoVioReadRange(140500, &dist, &maxRange, &ts), MICOVIO_RANGE_INVALID);

    // Stale after MICOVIO_RANGE_TIMEOUT_US (150 ms).
    EXPECT_EQ(micoVioReadRange(300000, &dist, &maxRange, &ts), MICOVIO_RANGE_STALE);
}

TEST_F(MicoVioEstimatorTest, ConvergesAccelBiasAndCompensates15msDelayWith90DegYawOffset)
{
    // FC yaw = 0 deg, VIO yaw = +90 deg (craft nose points Local East).
    // Static IMU bias in FC frame: North = -25 cm/s^2, East = +20 cm/s^2.
    // Rotated into VIO local frame (+90 deg CW):
    //   Local North accel bias = cos(90)*(-25) - sin(90)*(+20) = -20 cm/s^2 -> bx should converge to +20 cm/s^2
    //   Local East  accel bias = sin(90)*(-25) + cos(90)*(+20) = -25 cm/s^2 -> by should converge to +25 cm/s^2
    const float fcBiasN = -25.0f;
    const float fcBiasE = +20.0f;
    timeUs_t t = 1000000;

    // 20 seconds of stationary hover at (N=100cm, E=-50cm, alt=120cm) to converge bias
    for (int step = 0; step < 2000; step++) {
        t += 10000; // 100 Hz
        micoVioEstimatorImu(t, fcBiasN, fcBiasE, 0.0f, 0.0f);
        if (step >= 5 && step % 2 == 0) { // 50 Hz ODOMETRY, 15 ms delayed
            sendOdometryPacket(t, (uint64_t)t, 1.00f, -0.50f, -1.20f, 90.0f);
        }
    }

    ASSERT_TRUE(micoVioEstimatorIsTracking(t));
    const micoVioEstimate_t *est = micoVioEstimatorGetEstimate();
    EXPECT_NEAR(est->northCm, 100.0f, 1.0f);
    EXPECT_NEAR(est->eastCm, -50.0f, 1.0f);
    EXPECT_NEAR(est->velNorthCms, 0.0f, 2.0f);
    EXPECT_NEAR(est->velEastCms, 0.0f, 2.0f);
    EXPECT_NEAR(est->accelBiasNorthCmss, +20.0f, 3.0f);
    EXPECT_NEAR(est->accelBiasEastCmss, +25.0f, 3.0f);
    EXPECT_NEAR(est->yawDeg, 90.0f, 0.5f);

    // Now accelerate forward (FC North = +100 cm/s^2) for 1 second -> physically moves Local EAST!
    const float aFwd = 100.0f;
    const timeUs_t tMoveStart = t;
    for (int step = 1; step <= 100; step++) {
        t += 10000;
        const float elapsedS = (t - tMoveStart) * 1e-6f;
        micoVioEstimatorImu(t, aFwd + fcBiasN, fcBiasE, 0.0f, 0.0f);
        if (step % 2 == 0) {
            // Delayed observation represents pose 15 ms ago!
            const float obsS = fmaxf(0.0f, elapsedS - 0.015f);
            const float trueEastCm = -50.0f + 0.5f * aFwd * obsS * obsS;
            sendOdometryPacket(t, (uint64_t)t, 1.00f, trueEastCm * 0.01f, -1.20f, 90.0f);
        }
    }

    // At t = 1.0 s: true Local East = -50 + 0.5*100*1^2 = 0 cm, true velEast = +100 cm/s, Local North unchanged.
    est = micoVioEstimatorGetEstimate();
    EXPECT_NEAR(est->northCm, 100.0f, 2.0f);
    EXPECT_NEAR(est->eastCm, 0.0f, 2.5f);
    EXPECT_NEAR(est->velNorthCms, 0.0f, 3.0f);
    EXPECT_NEAR(est->velEastCms, 100.0f, 5.0f);
}

TEST_F(MicoVioEstimatorTest, AbsorbsMicroStepJumpWithoutVelocityImpulse)
{
    timeUs_t t = 1000000;
    for (int step = 0; step < 100; step++) {
        t += 10000;
        micoVioEstimatorImu(t, 0.0f, 0.0f, 0.0f, 0.0f);
        if (step >= 5 && step % 2 == 0) {
            sendOdometryPacket(t, (uint64_t)t, 0.0f, 0.0f, -1.0f, 0.0f);
        }
    }
    ASSERT_TRUE(micoVioEstimatorIsTracking(t));

    // Inject a 1.2 cm non-kinematic VIO keyframe map snap on North.
    t += 10000;
    micoVioEstimatorImu(t, 0.0f, 0.0f, 0.0f, 0.0f);
    t += 10000;
    micoVioEstimatorImu(t, 0.0f, 0.0f, 0.0f, 0.0f);
    sendOdometryPacket(t, (uint64_t)t, 0.012f, 0.0f, -1.0f, 0.0f);

    const micoVioEstimate_t *est = micoVioEstimatorGetEstimate();
    EXPECT_EQ(est->stepCount, 1u);
    EXPECT_NEAR(est->northCm, 1.2f, 0.1f);
    EXPECT_NEAR(est->velNorthCms, 0.0f, 0.5f); // Zero velocity impulse!
}

TEST_F(MicoVioEstimatorTest, VerticalOdomZTracks100msDelayedMotionAndAbsorbsZStep)
{
    timeUs_t t = 1000000;
    // Warm up ODOM-z Z-KF at z = 100 cm (ODOMETRY z = -1.00 m) with -10 cm/s^2 vertical IMU bias.
    // Wait >= 120 ms before first ODOM frame so 100 ms IMU history is populated.
    for (int step = 0; step < 800; step++) {
        t += 10000;
        micoVioEstimatorImu(t, 0.0f, 0.0f, 0.0f, -10.0f);
        if (step >= 12 && step % 2 == 0) {
            sendOdometryPacket(t, (uint64_t)t, 0.0f, 0.0f, -1.00f, 0.0f);
        }
    }
    ASSERT_TRUE(micoVioEstimatorVerticalValid(t));
    const micoVioVerticalEstimate_t *vz = micoVioEstimatorGetVertical();
    EXPECT_NEAR(vz->altCm, 100.0f, 0.5f);
    EXPECT_NEAR(vz->velCms, 0.0f, 1.0f);
    EXPECT_NEAR(vz->accelBiasCmss, +10.0f, 2.5f);

    // Track a C1-continuous 0.4 Hz, 20 cm peak-to-peak vertical oscillation with 100 ms ODOM-z lag.
    const float ampCm = 10.0f;
    const float omega = 2.0f * M_PIf * 0.4f;
    const timeUs_t tSinStart = t;
    float maxPosErr = 0.0f;
    float maxVelErr = 0.0f;
    for (int step = 1; step <= 250; step++) {
        t += 10000;
        const float sNow = (t - tSinStart) * 1e-6f;
        const float trueZ = 100.0f + ampCm * (1.0f - cosf(omega * sNow));
        const float trueV = ampCm * omega * sinf(omega * sNow);
        const float trueA = ampCm * omega * omega * cosf(omega * sNow);
        micoVioEstimatorImu(t, 0.0f, 0.0f, 0.0f, trueA - 10.0f);
        if (step % 2 == 0) {
            const float sObs = fmaxf(0.0f, sNow - 0.100f);
            const float obsZ = 100.0f + ampCm * (1.0f - cosf(omega * sObs));
            sendOdometryPacket(t, (uint64_t)t, 0.0f, 0.0f, -obsZ * 0.01f, 0.0f);
        }
        if (step >= 50) {
            vz = micoVioEstimatorGetVertical();
            maxPosErr = fmaxf(maxPosErr, fabsf(vz->altCm - trueZ));
            maxVelErr = fmaxf(maxVelErr, fabsf(vz->velCms - trueV));
        }
    }
    EXPECT_LT(maxPosErr, 0.45f);
    EXPECT_LT(maxVelErr, 1.2f);

    // Inject a 12 cm VIO Z map step (between 8 cm and 30 cm) -> absorbed into frame offset cleanly!
    const float zBeforeStep = micoVioEstimatorGetVertical()->altCm;
    t += 20000;
    micoVioEstimatorImu(t - 10000, 0.0f, 0.0f, 0.0f, -10.0f);
    micoVioEstimatorImu(t, 0.0f, 0.0f, 0.0f, -10.0f);
    sendOdometryPacket(t, (uint64_t)t, 0.0f, 0.0f, -(zBeforeStep + 12.0f) * 0.01f, 0.0f);

    vz = micoVioEstimatorGetVertical();
    EXPECT_TRUE(vz->valid);
    EXPECT_EQ(vz->stepCount, 1u);
    EXPECT_NEAR(vz->altCm, zBeforeStep, 1.5f);
    EXPECT_NEAR(vz->velCms, 0.0f, 2.0f);

    // Inject a >30 cm relocalization jump -> resets Z-KF cleanly.
    const uint32_t epochBefore = vz->epoch;
    t += 20000;
    micoVioEstimatorImu(t - 10000, 0.0f, 0.0f, 0.0f, -10.0f);
    micoVioEstimatorImu(t, 0.0f, 0.0f, 0.0f, -10.0f);
    sendOdometryPacket(t, (uint64_t)t, 0.0f, 0.0f, -(zBeforeStep + 50.0f) * 0.01f, 0.0f);
    EXPECT_FALSE(micoVioEstimatorVerticalValid(t));

    // Next frame re-initializes with incremented epoch.
    t += 20000;
    micoVioEstimatorImu(t - 10000, 0.0f, 0.0f, 0.0f, -10.0f);
    micoVioEstimatorImu(t, 0.0f, 0.0f, 0.0f, -10.0f);
    sendOdometryPacket(t, (uint64_t)t, 0.0f, 0.0f, -(zBeforeStep + 50.0f) * 0.01f, 0.0f);
    vz = micoVioEstimatorGetVertical();
    EXPECT_TRUE(micoVioEstimatorVerticalValid(t));
    EXPECT_EQ(vz->epoch, epochBefore + 1u);
}

TEST_F(MicoVioEstimatorTest, DirectRangeZTracksDelayedMotionAndRejectsTransientStep)
{
    timeUs_t t = 1000000;
    // Warm up direct ToF Z-KF at 100 cm AGL with -15 cm/s^2 vertical IMU bias (43 Hz ToF).
    for (int step = 0; step < 800; step++) {
        t += 10000; // 100 Hz IMU
        micoVioEstimatorImu(t, 0.0f, 0.0f, 0.0f, -15.0f);
        if (step >= 10 && step % 2 == 0) {
            micoVioEstimatorObserveRange(100.0f, t);
        }
    }
    ASSERT_TRUE(micoVioEstimatorRangeValid(t));
    const micoVioVerticalEstimate_t *rz = micoVioEstimatorGetRange();
    EXPECT_NEAR(rz->altCm, 100.0f, 0.5f);
    EXPECT_NEAR(rz->velCms, 0.0f, 1.0f);
    EXPECT_NEAR(rz->accelBiasCmss, +15.0f, 2.5f);

    // Track a C1-continuous 0.4 Hz, 20 cm peak-to-peak vertical oscillation with 50 ms ToF delay.
    // Using (1 - cos(wt)) ensures v(0) = 0 and v(T) = 0 so IMU kinematics match true trajectory.
    const float ampCm = 10.0f;
    const float omega = 2.0f * M_PIf * 0.4f;
    const timeUs_t tSinStart = t;
    float maxPosErr = 0.0f;
    float maxVelErr = 0.0f;
    for (int step = 1; step <= 250; step++) {
        t += 10000;
        const float sNow = (t - tSinStart) * 1e-6f;
        const float trueZ = 100.0f + ampCm * (1.0f - cosf(omega * sNow));
        const float trueV = ampCm * omega * sinf(omega * sNow);
        const float trueA = ampCm * omega * omega * cosf(omega * sNow);
        micoVioEstimatorImu(t, 0.0f, 0.0f, 0.0f, trueA - 15.0f);
        if (step % 2 == 0) {
            const float sObs = fmaxf(0.0f, sNow - 0.050f);
            const float obsZ = 100.0f + ampCm * (1.0f - cosf(omega * sObs));
            micoVioEstimatorObserveRange(obsZ, t);
        }
        if (step >= 50) {
            rz = micoVioEstimatorGetRange();
            maxPosErr = fmaxf(maxPosErr, fabsf(rz->altCm - trueZ));
            maxVelErr = fmaxf(maxVelErr, fabsf(rz->velCms - trueV));
        }
    }
    EXPECT_LT(maxPosErr, 0.35f);
    EXPECT_LT(maxVelErr, 1.0f);

    // Reject a transient 80 cm table step without velocity impulse, then re-anchor after 10 sustained hits.
    const float zBeforeStep = micoVioEstimatorGetRange()->altCm;
    for (int k = 0; k < 5; k++) {
        t += 20000;
        micoVioEstimatorImu(t - 10000, 0.0f, 0.0f, 0.0f, -15.0f);
        micoVioEstimatorImu(t, 0.0f, 0.0f, 0.0f, -15.0f);
        micoVioEstimatorObserveRange(zBeforeStep + 80.0f, t);
    }
    rz = micoVioEstimatorGetRange();
    EXPECT_EQ(rz->stepCount, 0u);
    EXPECT_NEAR(rz->altCm, zBeforeStep, 1.0f);

    for (int k = 0; k < 5; k++) {
        t += 20000;
        micoVioEstimatorImu(t - 10000, 0.0f, 0.0f, 0.0f, -15.0f);
        micoVioEstimatorImu(t, 0.0f, 0.0f, 0.0f, -15.0f);
        micoVioEstimatorObserveRange(zBeforeStep + 80.0f, t);
    }
    rz = micoVioEstimatorGetRange();
    EXPECT_EQ(rz->stepCount, 1u);
    EXPECT_NEAR(rz->altCm, zBeforeStep + 80.0f, 1.0f);
}

TEST_F(MicoVioEstimatorTest, PositionEstimatorOdomZPrimaryIgnoresObstacleAndFallsBackBumpFreeToToF)
{
    memset(&acc, 0, sizeof(acc));
    acc.dev.acc_1G_rec = 1.0f;
    acc.accADC.z = 1.0f;
    memset(&rMat, 0, sizeof(rMat));
    rMat.m[0][0] = 1.0f;
    rMat.m[1][1] = 1.0f;
    rMat.m[2][2] = 1.0f;
    memset(&attitude, 0, sizeof(attitude));

    armingFlags = ARMED;
    flightModeFlags = ALT_HOLD_MODE;
    stubEnabledSensors = SENSOR_RANGEFINDER | SENSOR_BARO;
    detectedSensors[SENSOR_INDEX_RANGEFINDER] = RANGEFINDER_MICOVIO;
    stubRfHealthy = true;
    stubBaroAltCm = 0.0f;

    positionConfigMutable()->altitude_source = ALTITUDE_SOURCE_RANGEFINDER_PREFER;
    positionConfigMutable()->altitude_prefer_baro = 50;
    positionConfigMutable()->rangefinder_max_range_cm = 1000;
    gyroConfigMutable()->gyro_filter_debug_axis = FD_ROLL;

    stubMicros = 1000000;
    positionEstimatorInit();

    // 1) Start on ground (ODOM-z = 4 cm, ToF = 3 cm) and climb to 120 cm world altitude.
    for (int step = 0; step < 50; step++) {
        stubMicros += 10000;
        micoVioEstimatorImu(stubMicros, 0.0f, 0.0f, 0.0f, 0.0f);
        if (step >= 12 && step % 2 == 0) {
            stubRfAltCm = 3.0f;
            stubRfSampleTimeUs = stubMicros;
            micoVioEstimatorObserveRange(stubRfAltCm, stubMicros);
            sendOdometryPacket(stubMicros, (uint64_t)stubMicros, 0.0f, 0.0f, -0.04f, 0.0f);
        }
        positionEstimatorUpdate();
    }
    ASSERT_TRUE(positionEstimatorUsesMicoVioZ());
    ASSERT_EQ(positionEstimatorGetMicoVioZSource(), MICOVIO_Z_SOURCE_ODOM);
    ASSERT_FALSE(positionEstimatorIsMicoVioBridgeActive());
    EXPECT_NEAR(positionEstimatorGetAltitudeCm(), 0.0f, 1.0f);

    // Climb smoothly from 0 -> 120 cm over 2.0 s using a C1-continuous raised-cosine profile
    // so IMU acceleration matches the physical climb kinematics, then hover for 1.0 s.
    const float climbDurationS = 2.0f;
    const float omega = M_PIf / climbDurationS;
    for (int step = 1; step <= 300; step++) {
        stubMicros += 10000;
        const float sNow = step * 0.01f;
        const float aTrue = (sNow <= climbDurationS) ? (60.0f * omega * omega * cosf(omega * sNow)) : 0.0f;
        micoVioEstimatorImu(stubMicros, 0.0f, 0.0f, 0.0f, aTrue);
        if (step % 2 == 0) {
            const float sTof = fmaxf(0.0f, sNow - 0.050f);
            const float zTof = (sTof <= climbDurationS) ? (60.0f * (1.0f - cosf(omega * sTof))) : 120.0f;
            const float sOdom = fmaxf(0.0f, sNow - 0.100f);
            const float zOdom = (sOdom <= climbDurationS) ? (60.0f * (1.0f - cosf(omega * sOdom))) : 120.0f;
            stubRfAltCm = 3.0f + zTof;
            stubRfSampleTimeUs = stubMicros;
            micoVioEstimatorObserveRange(stubRfAltCm, stubMicros);
            sendOdometryPacket(stubMicros, (uint64_t)stubMicros, 0.0f, 0.0f, -(4.0f + zOdom) * 0.01f, 0.0f);
        }
        positionEstimatorUpdate();
    }
    const float cruiseAltCm = positionEstimatorGetAltitudeCm();
    EXPECT_NEAR(cruiseAltCm, 120.0f, 1.0f);
    EXPECT_EQ(positionEstimatorGetMicoVioZSource(), MICOVIO_Z_SOURCE_ODOM);

    // 2) Fly over a 70 cm tall table: ToF drops from 123 cm -> 53 cm while ODOM-z stays flat at 124 cm!
    for (int step = 0; step < 60; step++) {
        stubMicros += 10000;
        micoVioEstimatorImu(stubMicros, 0.0f, 0.0f, 0.0f, 0.0f);
        if (step % 2 == 0) {
            stubRfAltCm = 53.0f;
            stubRfSampleTimeUs = stubMicros;
            micoVioEstimatorObserveRange(stubRfAltCm, stubMicros);
            sendOdometryPacket(stubMicros, (uint64_t)stubMicros, 0.0f, 0.0f, -1.24f, 0.0f);
        }
        positionEstimatorUpdate();
    }
    // World altitude must stay flat over the obstacle!
    EXPECT_EQ(positionEstimatorGetMicoVioZSource(), MICOVIO_Z_SOURCE_ODOM);
    EXPECT_NEAR(positionEstimatorGetAltitudeCm(), cruiseAltCm, 0.5f);

    // 3) VIO drops out right over the 70 cm table! Wait >250 ms timeout while ToF keeps streaming 53 cm.
    const float zBeforeLoss = positionEstimatorGetAltitudeCm();
    for (int step = 0; step < 40; step++) {
        stubMicros += 10000;
        micoVioEstimatorImu(stubMicros, 0.0f, 0.0f, 0.0f, 0.0f);
        if (step % 2 == 0) {
            stubRfAltCm = 53.0f;
            stubRfSampleTimeUs = stubMicros;
            micoVioEstimatorObserveRange(stubRfAltCm, stubMicros);
        }
        positionEstimatorUpdate();
    }
    // Must seamlessly hand over to ToF hot-standby with ZERO step jump despite the 70 cm table!
    EXPECT_TRUE(positionEstimatorUsesMicoVioZ());
    EXPECT_EQ(positionEstimatorGetMicoVioZSource(), MICOVIO_Z_SOURCE_TOF);
    EXPECT_TRUE(positionEstimatorIsMicoVioBridgeActive());
    EXPECT_NEAR(positionEstimatorGetAltitudeCm(), zBeforeLoss, 0.5f);

    // 4) VIO recovers with a shifted map origin (ODOM-z = 200 cm instead of 124 cm) -> bump-free return!
    const float zBeforeRecovery = positionEstimatorGetAltitudeCm();
    for (int step = 0; step < 20; step++) {
        stubMicros += 10000;
        micoVioEstimatorImu(stubMicros, 0.0f, 0.0f, 0.0f, 0.0f);
        if (step % 2 == 0) {
            stubRfAltCm = 53.0f;
            stubRfSampleTimeUs = stubMicros;
            micoVioEstimatorObserveRange(stubRfAltCm, stubMicros);
            sendOdometryPacket(stubMicros, (uint64_t)stubMicros, 0.0f, 0.0f, -2.00f, 0.0f, 100, 1);
        }
        positionEstimatorUpdate();
    }
    EXPECT_EQ(positionEstimatorGetMicoVioZSource(), MICOVIO_Z_SOURCE_ODOM);
    EXPECT_FALSE(positionEstimatorIsMicoVioBridgeActive());
    EXPECT_NEAR(positionEstimatorGetAltitudeCm(), zBeforeRecovery, 0.5f);
}

TEST_F(MicoVioEstimatorTest, PositionEstimatorRangefinderOnlyKeepsToFPrimaryForABTesting)
{
    memset(&acc, 0, sizeof(acc));
    acc.dev.acc_1G_rec = 1.0f;
    acc.accADC.z = 1.0f;
    memset(&rMat, 0, sizeof(rMat));
    rMat.m[0][0] = 1.0f;
    rMat.m[1][1] = 1.0f;
    rMat.m[2][2] = 1.0f;
    memset(&attitude, 0, sizeof(attitude));

    armingFlags = ARMED;
    flightModeFlags = ALT_HOLD_MODE;
    stubEnabledSensors = SENSOR_RANGEFINDER;
    detectedSensors[SENSOR_INDEX_RANGEFINDER] = RANGEFINDER_MICOVIO;
    stubRfHealthy = true;

    positionConfigMutable()->altitude_source = ALTITUDE_SOURCE_RANGEFINDER_ONLY;
    positionConfigMutable()->rangefinder_max_range_cm = 1000;
    gyroConfigMutable()->gyro_filter_debug_axis = FD_ROLL;

    stubMicros = 1000000;
    positionEstimatorInit();

    for (int step = 0; step < 50; step++) {
        stubMicros += 10000;
        micoVioEstimatorImu(stubMicros, 0.0f, 0.0f, 0.0f, 0.0f);
        if (step >= 12 && step % 2 == 0) {
            stubRfAltCm = 100.0f;
            stubRfSampleTimeUs = stubMicros;
            micoVioEstimatorObserveRange(stubRfAltCm, stubMicros);
            sendOdometryPacket(stubMicros, (uint64_t)stubMicros, 0.0f, 0.0f, -1.00f, 0.0f);
        }
        positionEstimatorUpdate();
    }
    EXPECT_TRUE(positionEstimatorUsesMicoVioZ());
    EXPECT_EQ(positionEstimatorGetMicoVioZSource(), MICOVIO_Z_SOURCE_TOF);
    EXPECT_FALSE(positionEstimatorIsMicoVioBridgeActive());

    // Drop ToF -> falls back cleanly to ODOM-z bridge.
    stubRfHealthy = false;
    for (int step = 0; step < 20; step++) {
        stubMicros += 10000;
        micoVioEstimatorImu(stubMicros, 0.0f, 0.0f, 0.0f, 0.0f);
        if (step % 2 == 0) {
            sendOdometryPacket(stubMicros, (uint64_t)stubMicros, 0.0f, 0.0f, -1.00f, 0.0f);
        }
        positionEstimatorUpdate();
    }
    EXPECT_TRUE(positionEstimatorUsesMicoVioZ());
    EXPECT_EQ(positionEstimatorGetMicoVioZSource(), MICOVIO_Z_SOURCE_ODOM);
    EXPECT_TRUE(positionEstimatorIsMicoVioBridgeActive());
}

} // namespace
