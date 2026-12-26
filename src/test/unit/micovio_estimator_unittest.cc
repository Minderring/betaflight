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
#include "common/maths.h"
#include "io/micovio.h"
#include "flight/micovio_estimator.h"
#include "telemetry/mavlink_lib.h"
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

TEST_F(MicoVioEstimatorTest, VerticalBridgeTracksDelayedClimbAndAbsorbsZStep)
{
    timeUs_t t = 1000000;
    // Warm up Z-KF at z = 100 cm (ODOMETRY z = -1.00 m) with -10 cm/s^2 vertical IMU bias.
    for (int step = 0; step < 300; step++) {
        t += 10000;
        micoVioEstimatorImu(t, 0.0f, 0.0f, 0.0f, -10.0f);
        if (step >= 10 && step % 2 == 0) {
            sendOdometryPacket(t, (uint64_t)t, 0.0f, 0.0f, -1.00f, 0.0f);
        }
    }
    ASSERT_TRUE(micoVioEstimatorVerticalValid(t));
    const micoVioVerticalEstimate_t *vz = micoVioEstimatorGetVertical();
    EXPECT_NEAR(vz->altCm, 100.0f, 1.0f);
    EXPECT_NEAR(vz->velCms, 0.0f, 2.0f);
    EXPECT_NEAR(vz->accelBiasCmss, +10.0f, 3.0f);

    // Inject a 5 cm VIO Z map jump (between 2 cm and 15 cm) -> absorbed into frame offset cleanly!
    t += 20000;
    micoVioEstimatorImu(t - 10000, 0.0f, 0.0f, 0.0f, -10.0f);
    micoVioEstimatorImu(t, 0.0f, 0.0f, 0.0f, -10.0f);
    sendOdometryPacket(t, (uint64_t)t, 0.0f, 0.0f, -1.05f, 0.0f);

    vz = micoVioEstimatorGetVertical();
    EXPECT_TRUE(vz->valid);
    EXPECT_EQ(vz->stepCount, 1u);
    EXPECT_NEAR(vz->altCm, 100.0f, 1.5f);
    EXPECT_NEAR(vz->velCms, 0.0f, 2.0f);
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

} // namespace
