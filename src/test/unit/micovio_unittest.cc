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

#include <array>
#include <cstring>
#include <deque>
#include <limits>
#include <vector>

#include "gtest/gtest.h"

extern "C" {
#include "platform.h"
#include "common/encoding.h"
#include "drivers/rangefinder/rangefinder.h"
#include "drivers/rangefinder/rangefinder_micovio.h"
#include "io/serial.h"
#include "io/micovio.h"
#include "blackbox/blackbox_micovio.h"
}

static serialPort_t mockPort;
static serialPortConfig_t config;
static bool hasConfig, canOpen;
static timeUs_t now;
static std::deque<uint8_t> input;
static std::vector<std::vector<uint8_t>> recorded;
static std::vector<uint32_t> timestamps;

extern "C" {
const uint32_t baudRates[BAUD_COUNT] = {0, 9600, 19200, 38400, 57600, 115200, 230400, 250000,
    400000, 460800, 500000, 921600, 1000000, 1500000, 2000000, 2470000};
const serialPortConfig_t *findSerialPortConfig(serialPortFunction_e function)
{
    EXPECT_EQ(FUNCTION_MICOVIO, function);
    return hasConfig ? &config : nullptr;
}
serialPort_t *openSerialPort(serialPortIdentifier_e id, serialPortFunction_e function,
    serialReceiveCallbackPtr cb, void *, uint32_t baud, portMode_e mode, portOptions_e options)
{
    EXPECT_EQ(SERIAL_PORT_UART4, id);
    EXPECT_EQ(FUNCTION_MICOVIO, function);
    EXPECT_EQ(nullptr, cb);
    EXPECT_EQ(921600u, baud);
    EXPECT_EQ(MODE_RX, mode);
    EXPECT_EQ(SERIAL_NOT_INVERTED, options);
    return canOpen ? &mockPort : nullptr;
}
void closeSerialPort(serialPort_t *p) { EXPECT_EQ(&mockPort, p); }
uint32_t serialRxBytesWaiting(const serialPort_t *p) { EXPECT_EQ(&mockPort, p); return input.size(); }
uint8_t serialRead(serialPort_t *p)
{
    EXPECT_EQ(&mockPort, p);
    EXPECT_FALSE(input.empty());
    const uint8_t b = input.front();
    input.pop_front();
    return b;
}
timeUs_t micros(void) { return now; }
void blackboxMicoVioLogPacket(uint32_t receivedAt, const uint8_t *packet, uint16_t length)
{
    timestamps.push_back(receivedAt);
    recorded.emplace_back(packet, packet + length);
}
}

class MicoVioTest : public ::testing::Test {
protected:
    mavlink_status_t sender = {};
    void SetUp() override
    {
        hasConfig = canOpen = true;
        config.identifier = SERIAL_PORT_UART4;
        now = 20000;
        input.clear();
        recorded.clear();
        timestamps.clear();
        ASSERT_TRUE(micoVioInit());
        ASSERT_TRUE(micoVioGetStats()->portOpen);
        ASSERT_EQ(nullptr, micoVioDistance());
        ASSERT_EQ(nullptr, micoVioOdometry());
    }

    std::vector<uint8_t> distancePacket(const mavlink_distance_sensor_t &d)
    {
        mavlink_message_t msg;
        mavlink_msg_distance_sensor_encode_status(42, 191, &sender, &msg, &d);
        return encode(msg);
    }
    std::vector<uint8_t> odometryPacket(const mavlink_odometry_t &o, uint8_t componentId = 191)
    {
        mavlink_message_t msg;
        mavlink_msg_odometry_encode_status(42, componentId, &sender, &msg, &o);
        return encode(msg);
    }
    static mavlink_odometry_t localOdometry()
    {
        mavlink_odometry_t o = {};
        o.frame_id = MAV_FRAME_LOCAL_FRD;
        o.child_frame_id = MAV_FRAME_BODY_FRD;
        o.quality = 80;
        o.reset_counter = 132;
        o.q[0] = 1.0f;
        return o;
    }
    static std::vector<uint8_t> encode(const mavlink_message_t &msg)
    {
        std::array<uint8_t, MAVLINK_MAX_PACKET_LEN> bytes;
        const unsigned size = mavlink_msg_to_send_buffer(bytes.data(), &msg);
        return {bytes.begin(), bytes.begin() + size};
    }
    static void receive(const std::vector<uint8_t> &bytes)
    {
        input.insert(input.end(), bytes.begin(), bytes.end());
        while (!input.empty()) {
            ++now;
            micoVioUpdate(now);
        }
    }
};

TEST_F(MicoVioTest, ConvertsBodyVelocityAndHeadingInTheFixedLocalFrame)
{
    mavlink_odometry_t o = localOdometry();
    o.x = 1.25f;
    o.y = -2.5f;
    o.z = std::numeric_limits<float>::quiet_NaN(); // No vertical position observation is used.
    o.vx = 1.0f;
    o.vy = -0.5f;
    o.vz = 2.0f;
    sender.current_tx_seq = 77;
    receive(odometryPacket(o));
    const micoVioHorizontal_t *h;
    ASSERT_EQ(MICOVIO_HORIZONTAL_VALID, micoVioGetHorizontal(now, &h));
    EXPECT_FLOAT_EQ(125.0f, h->northCm);
    EXPECT_FLOAT_EQ(-250.0f, h->eastCm);
    EXPECT_FLOAT_EQ(100.0f, h->northVelocityCms);
    EXPECT_FLOAT_EQ(-50.0f, h->eastVelocityCms);
    EXPECT_FLOAT_EQ(0.0f, h->yawDeciDegrees);
    EXPECT_EQ(77, h->sequence);
    EXPECT_EQ(132, h->resetCounter);
    EXPECT_EQ(now, h->receivedAtUs);

    o.q[0] = o.q[3] = -0.70f; // +90 yaw, opposite quaternion sign and slightly non-unit.
    receive(odometryPacket(o));
    ASSERT_EQ(MICOVIO_HORIZONTAL_VALID, micoVioGetHorizontal(now, &h));
    EXPECT_FLOAT_EQ(125.0f, h->northCm);
    EXPECT_FLOAT_EQ(-250.0f, h->eastCm);
    EXPECT_NEAR(50.0f, h->northVelocityCms, 0.01f);
    EXPECT_NEAR(100.0f, h->eastVelocityCms, 0.01f);
    EXPECT_NEAR(900.0f, h->yawDeciDegrees, 0.01f);

    o.q[3] = -o.q[3]; // -90 yaw
    receive(odometryPacket(o));
    ASSERT_EQ(MICOVIO_HORIZONTAL_VALID, micoVioGetHorizontal(now, &h));
    EXPECT_NEAR(-900.0f, h->yawDeciDegrees, 0.01f);
    EXPECT_NEAR(-100.0f, h->eastVelocityCms, 0.01f);

    o.q[0] = 0.9659258f; o.q[2] = 0.2588190f; o.q[3] = 0.0f; // Nose 30 degrees up.
    o.vx = 0.0f; o.vy = 0.0f; o.vz = 1.0f;
    receive(odometryPacket(o));
    ASSERT_EQ(MICOVIO_HORIZONTAL_VALID, micoVioGetHorizontal(now, &h));
    EXPECT_NEAR(50.0f, h->northVelocityCms, 0.01f);
    EXPECT_NEAR(0.0f, h->eastVelocityCms, 0.01f);
}

TEST_F(MicoVioTest, RejectsInvalidHorizontalDataWithoutSuppressingRawLogging)
{
    const micoVioHorizontal_t *h;
    auto send = [&](const mavlink_odometry_t &o) {
        receive(odometryPacket(o));
        return micoVioGetHorizontal(now, &h);
    };
    EXPECT_EQ(MICOVIO_HORIZONTAL_NO_DATA, micoVioGetHorizontal(now, &h));
    mavlink_odometry_t o = localOdometry();
    o.quality = -1;
    EXPECT_EQ(MICOVIO_HORIZONTAL_BAD_QUALITY, send(o));
    EXPECT_EQ(-1, h->quality);
    o.quality = 0;
    EXPECT_EQ(MICOVIO_HORIZONTAL_BAD_QUALITY, send(o));
    o = localOdometry(); o.child_frame_id = MAV_FRAME_LOCAL_FRD;
    EXPECT_EQ(MICOVIO_HORIZONTAL_VALID, send(o)); // Only the diagnostic twist requires BODY_FRD.
    EXPECT_FALSE(isFiniteFloat(h->eastVelocityCms));
    o = localOdometry(); o.frame_id = MAV_FRAME_LOCAL_NED;
    EXPECT_EQ(MICOVIO_HORIZONTAL_BAD_FRAME, send(o));
    o = localOdometry(); o.q[0] = 0.0f;
    EXPECT_EQ(MICOVIO_HORIZONTAL_BAD_DATA, send(o));
    o = localOdometry(); o.q[0] = std::numeric_limits<float>::quiet_NaN();
    EXPECT_EQ(MICOVIO_HORIZONTAL_BAD_DATA, send(o));
    o = localOdometry(); o.q[0] = o.q[2] = 0.7071068f;
    EXPECT_EQ(MICOVIO_HORIZONTAL_BAD_DATA, send(o));
    o = localOdometry(); o.x = std::numeric_limits<float>::infinity();
    EXPECT_EQ(MICOVIO_HORIZONTAL_BAD_DATA, send(o));
    o = localOdometry(); o.vz = std::numeric_limits<float>::quiet_NaN();
    EXPECT_EQ(MICOVIO_HORIZONTAL_VALID, send(o));
    EXPECT_FALSE(isFiniteFloat(h->northVelocityCms));
    o = localOdometry(); o.vy = std::numeric_limits<float>::max();
    EXPECT_EQ(MICOVIO_HORIZONTAL_VALID, send(o)); // Finite m/s may overflow diagnostic cm/s.
    EXPECT_FALSE(isFiniteFloat(h->eastVelocityCms));
    EXPECT_EQ(10u, recorded.size());
    EXPECT_EQ(10u, micoVioGetStats()->odometryFrames);
}

TEST_F(MicoVioTest, DerivesVelocityFromLocalPositionsUsingSensorTime)
{
    auto o = localOdometry();
    o.vx = 1000.0f; // Deliberately unrelated to the position history.
    o.vy = -700.0f;
    const micoVioHorizontal_t *h;
    auto send = [&](unsigned elapsedUs) {
        o.time_usec = UINT64_C(1700000000000000) + elapsedUs;
        o.x = elapsedUs * 1e-6f;   // +1 m/s north
        o.y = -2.0f * o.x;         // -2 m/s east
        now += 8000;               // Uneven UART delivery relative to sensor time.
        receive(odometryPacket(o));
        ASSERT_EQ(MICOVIO_HORIZONTAL_VALID, micoVioGetHorizontal(now, &h));
    };
    send(0);
    EXPECT_FALSE(h->positionRateValid);
    send(39000);
    EXPECT_FALSE(h->positionRateValid);
    send(50000);
    ASSERT_TRUE(h->positionRateValid);
    EXPECT_NEAR(100.0f, h->northPositionRateCms, 0.001f);
    EXPECT_NEAR(-200.0f, h->eastPositionRateCms, 0.001f);
    send(83000);
    ASSERT_TRUE(h->positionRateValid);
    EXPECT_NEAR(100.0f, h->northPositionRateCms, 0.001f);
    EXPECT_NEAR(-200.0f, h->eastPositionRateCms, 0.001f);
    EXPECT_FLOAT_EQ(100000.0f, h->northVelocityCms);

    // A later packet with the same stamp cannot move or refresh the held sample.
    const timeUs_t observationUs = h->receivedAtUs;
    o.x = 500.0f;
    receive(odometryPacket(o));
    ASSERT_EQ(MICOVIO_HORIZONTAL_VALID, micoVioGetHorizontal(now, &h));
    EXPECT_EQ(h->receivedAtUs, observationUs);
    EXPECT_NEAR(h->northCm, 8.3f, 0.001f);
    EXPECT_NEAR(h->northPositionRateCms, 100.0f, 0.001f);
    // Stop moving for 200 ms. The 100 ms filter decays by 100 / (100 + 200).
    o.x = 0.083f;
    o.time_usec += 200000;
    receive(odometryPacket(o));
    ASSERT_EQ(MICOVIO_HORIZONTAL_VALID, micoVioGetHorizontal(now, &h));
    EXPECT_NEAR(h->northPositionRateCms, 100.0f / 3.0f, 0.001f);
    EXPECT_NEAR(h->eastPositionRateCms, -200.0f / 3.0f, 0.001f);
}

TEST_F(MicoVioTest, LimitsVelocityChangeFromASinglePositionStepAlongItsDirection)
{
    auto o = localOdometry();
    o.time_usec = 1000000;
    const micoVioHorizontal_t *h;
    auto send = [&](unsigned dtUs) {
        o.time_usec += dtUs;
        receive(odometryPacket(o));
        ASSERT_EQ(MICOVIO_HORIZONTAL_VALID, micoVioGetHorizontal(now, &h));
    };
    send(0);
    send(50000);
    ASSERT_TRUE(h->positionRateValid);
    EXPECT_FLOAT_EQ(0, h->northPositionRateCms);

    // A 5 cm step in one 10 ms sensor interval. Keep the pose and limit the rate.
    o.x = 0.03f;
    o.y = -0.04f;
    send(10000);
    const float limit = 980.665f * 0.010f;
    ASSERT_TRUE(h->positionRateValid);
    EXPECT_NEAR(3.0f, h->northCm, 0.001f);
    EXPECT_NEAR(-4.0f, h->eastCm, 0.001f);
    EXPECT_NEAR(0.6f * limit, h->northPositionRateCms, 0.001f);
    EXPECT_NEAR(-0.8f * limit, h->eastPositionRateCms, 0.001f);
    send(20000); // No catch-up from the clipped part of the first step.
    EXPECT_NEAR(0.6f * limit / 1.2f, h->northPositionRateCms, 0.001f);
    EXPECT_NEAR(-0.8f * limit / 1.2f, h->eastPositionRateCms, 0.001f);

    // The same estimator still converges to the steady slope of a moving pose.
    for (unsigned i = 0; i < 100; ++i) {
        o.x -= 0.006f;
        o.y += 0.008f;
        send(20000);
    }
    ASSERT_TRUE(h->positionRateValid);
    EXPECT_NEAR(-30.0f, h->northPositionRateCms, 0.001f);
    EXPECT_NEAR(40.0f, h->eastPositionRateCms, 0.001f);

    // Finite metre coordinates whose squared rate change overflows must re-warm.
    o.x = 1e21f;
    send(20000);
    EXPECT_FALSE(h->positionRateValid);
    send(50000);
    ASSERT_TRUE(h->positionRateValid);
    EXPECT_FLOAT_EQ(0, h->northPositionRateCms);
}

TEST_F(MicoVioTest, WarmsUpAgainOnClockChangeOrGapWithoutBridgingPositions)
{
    auto o = localOdometry();
    o.vx = std::numeric_limits<float>::infinity();
    const micoVioHorizontal_t *h;
    auto send = [&](uint64_t sensorUs, float northM, timeUs_t receiptUs) {
        o.time_usec = sensorUs;
        o.x = northM;
        now = receiptUs - 1;
        receive(odometryPacket(o));
        return micoVioGetHorizontal(now, &h);
    };
    const auto valid = MICOVIO_HORIZONTAL_VALID;
    EXPECT_EQ(valid, send(1000000, 0, 20000));
    EXPECT_EQ(valid, send(1050000, 0, 50000));
    ASSERT_TRUE(h->positionRateValid);
    EXPECT_FLOAT_EQ(0, h->northPositionRateCms);
    EXPECT_FALSE(isFiniteFloat(h->northVelocityCms));
    uint32_t epoch = h->referenceEpoch;
    EXPECT_EQ(valid, send(1500000, 40, 70000)); // Sensor gap, even though UART is fresh.
    EXPECT_FALSE(h->positionRateValid);
    EXPECT_NE(epoch, h->referenceEpoch);
    EXPECT_EQ(valid, send(1550000, 40, 100000));
    ASSERT_TRUE(h->positionRateValid);
    EXPECT_FLOAT_EQ(0, h->northPositionRateCms);
    epoch = h->referenceEpoch;
    EXPECT_EQ(MICOVIO_HORIZONTAL_RESET, send(9000, 60, 120000)); // Clock restarted.
    EXPECT_EQ(valid, send(19000, 60, 140000));
    EXPECT_FALSE(h->positionRateValid);
    EXPECT_NE(epoch, h->referenceEpoch);
    EXPECT_EQ(valid, send(69000, 60, 160000));
    ASSERT_TRUE(h->positionRateValid);
    EXPECT_FLOAT_EQ(0, h->northPositionRateCms);

    // Zero sensor timestamps use FC intervals; switching clocks starts a fresh baseline.
    epoch = h->referenceEpoch;
    EXPECT_EQ(valid, send(0, 80, 180000));
    EXPECT_FALSE(h->positionRateValid);
    EXPECT_NE(epoch, h->referenceEpoch);
    EXPECT_EQ(valid, send(0, 80.125f, 242500));
    ASSERT_TRUE(h->positionRateValid);
    EXPECT_NEAR(200.0f, h->northPositionRateCms, 0.001f);
    EXPECT_EQ(valid, send(2000000, 500, 262500));
    EXPECT_FALSE(h->positionRateValid);
    EXPECT_EQ(valid, send(2050000, 500, 302500));
    ASSERT_TRUE(h->positionRateValid);
    EXPECT_FLOAT_EQ(0, h->northPositionRateCms);

    // Loss of pose quality and local resets also discard a large coordinate step.
    o.quality = 0;
    EXPECT_EQ(MICOVIO_HORIZONTAL_BAD_QUALITY, send(2070000, 501, 322500));
    o.quality = 80;
    EXPECT_EQ(valid, send(2090000, -100, 342500));
    EXPECT_FALSE(h->positionRateValid);
    EXPECT_EQ(valid, send(2140000, -100, 392500));
    ASSERT_TRUE(h->positionRateValid);
    EXPECT_FLOAT_EQ(0, h->northPositionRateCms);
    ++o.reset_counter;
    EXPECT_EQ(MICOVIO_HORIZONTAL_RESET, send(2160000, 0, 412500));
    EXPECT_EQ(valid, send(2180000, 4, 432500));
    EXPECT_FALSE(h->positionRateValid);
    EXPECT_EQ(valid, send(2230000, 4, 482500));
    ASSERT_TRUE(h->positionRateValid);
    EXPECT_FLOAT_EQ(0, h->northPositionRateCms);
}

TEST_F(MicoVioTest, SeparatesReferenceResetsAndExpiresEvenAcrossClockWrap)
{
    mavlink_odometry_t o = localOdometry();
    const micoVioHorizontal_t *h;
    now = std::numeric_limits<timeUs_t>::max() - 10000;
    receive(odometryPacket(o));
    ASSERT_EQ(MICOVIO_HORIZONTAL_VALID, micoVioGetHorizontal(now, &h));
    o.reset_counter++;
    receive(odometryPacket(o));
    EXPECT_EQ(MICOVIO_HORIZONTAL_RESET, micoVioGetHorizontal(now, &h));
    EXPECT_EQ(o.reset_counter, h->resetCounter);
    receive(odometryPacket(o));
    ASSERT_EQ(MICOVIO_HORIZONTAL_VALID, micoVioGetHorizontal(now, &h));
    const timeUs_t receivedAt = h->receivedAtUs;
    now += 249999;
    EXPECT_EQ(MICOVIO_HORIZONTAL_VALID, micoVioGetHorizontal(now, &h));
    ++now;
    micoVioUpdate(now);
    EXPECT_EQ(MICOVIO_HORIZONTAL_STALE, micoVioGetHorizontal(now, &h));
    EXPECT_EQ(MICOVIO_HORIZONTAL_STALE, micoVioGetHorizontal(receivedAt + 1, &h));
    receive(odometryPacket(o));
    EXPECT_EQ(MICOVIO_HORIZONTAL_VALID, micoVioGetHorizontal(now, &h));
    ASSERT_TRUE(micoVioInit());
    EXPECT_EQ(MICOVIO_HORIZONTAL_NO_DATA, micoVioGetHorizontal(now, &h));
}

TEST_F(MicoVioTest, UnstampedPositionRateSurvivesFlightClockWrapAndRestartsAfterTimeout)
{
    auto o = localOdometry();
    const micoVioHorizontal_t *h;
    auto send = [&] {
        receive(odometryPacket(o));
        return micoVioGetHorizontal(now, &h);
    };
    now = std::numeric_limits<timeUs_t>::max() - 30000;
    ASSERT_EQ(MICOVIO_HORIZONTAL_VALID, send());
    ASSERT_FALSE(h->positionRateValid);
    o.x = 0.25f;
    now += 62499; // receive() advances the clock by 1 us.
    ASSERT_EQ(MICOVIO_HORIZONTAL_VALID, send());
    ASSERT_TRUE(h->positionRateValid);
    EXPECT_NEAR(400.0f, h->northPositionRateCms, 0.001f);
    const uint32_t epoch = h->referenceEpoch;
    now += 250000;
    o.x = -40.0f;
    ASSERT_EQ(MICOVIO_HORIZONTAL_VALID, send());
    EXPECT_FALSE(h->positionRateValid);
    EXPECT_NE(epoch, h->referenceEpoch);
    now += 50000;
    ASSERT_EQ(MICOVIO_HORIZONTAL_VALID, send());
    ASSERT_TRUE(h->positionRateValid);
    EXPECT_FLOAT_EQ(0, h->northPositionRateCms);
}

TEST_F(MicoVioTest, PreservesDiscontinuitiesAcrossControlTicks)
{
    auto o = localOdometry();
    uint8_t componentId = 191;
    const micoVioHorizontal_t *h;
    auto receiveFrame = [&] { receive(odometryPacket(o, componentId)); };
    auto validEpoch = [&] {
        ++o.time_usec;
        receiveFrame();
        EXPECT_EQ(MICOVIO_HORIZONTAL_VALID, micoVioGetHorizontal(now, &h));
        return h->referenceEpoch;
    };

    o.time_usec = 1000000;
    uint32_t epoch = validEpoch();
    o.time_usec += 20000;
    EXPECT_EQ(epoch, validEpoch());

    // The 100 Hz controller never polled the intervening invalid sample.
    o.quality = 0;
    receiveFrame();
    o.quality = 80;
    EXPECT_EQ(++epoch, validEpoch());
    o.reset_counter++;
    receiveFrame();
    EXPECT_EQ(++epoch, validEpoch());

    now += 250000;
    EXPECT_EQ(++epoch, validEpoch());
    // The UART stays busy, but the VIO keeps sending the very same measurement.
    for (unsigned i = 0; i < 15; ++i) {
        now += 20000;
        receiveFrame();
    }
    EXPECT_EQ(MICOVIO_HORIZONTAL_STALE, micoVioGetHorizontal(now, &h));
    EXPECT_EQ(++epoch, validEpoch());
    ++componentId;
    receiveFrame();
    EXPECT_EQ(MICOVIO_HORIZONTAL_RESET, micoVioGetHorizontal(now, &h));
    EXPECT_EQ(++epoch, validEpoch());
    o.time_usec = 20000;
    receiveFrame();
    EXPECT_EQ(MICOVIO_HORIZONTAL_RESET, micoVioGetHorizontal(now, &h));
    EXPECT_EQ(++epoch, validEpoch());
    ASSERT_TRUE(micoVioInit());
    EXPECT_EQ(++epoch, validEpoch());
}

TEST_F(MicoVioTest, DownwardRangefinderSharesUartAndConsumesEachSampleOnce)
{
    rangefinderDev_t dev = {};
    hasConfig = false;
    EXPECT_FALSE(micoVioRangefinderDetect(&dev));
    hasConfig = true;
    ASSERT_TRUE(micoVioRangefinderDetect(&dev));
    dev.init(&dev);
    EXPECT_LT(dev.read(&dev), 0);

    mavlink_distance_sensor_t distance = {};
    distance.type = MAV_DISTANCE_SENSOR_LASER;
    distance.orientation = MAV_SENSOR_ROTATION_PITCH_270;
    distance.min_distance = 2;
    distance.max_distance = 1200;
    distance.current_distance = 103;
    distance.signal_quality = 100;
    // The receiver's 32-bit clock can wrap while the aircraft is powered.
    now = std::numeric_limits<timeUs_t>::max() - 10000;
    receive(distancePacket(distance));
    const timeUs_t firstReceivedAt = now;
    distance.id = 1;
    receive(distancePacket(distance)); // An unrelated device must not overwrite the unread sample.
    distance.id = 0;
    EXPECT_EQ(103, dev.read(&dev));
    ASSERT_NE(nullptr, dev.sampleTimeUs);
    EXPECT_EQ(firstReceivedAt, *dev.sampleTimeUs);
    EXPECT_EQ(RANGEFINDER_NO_NEW_DATA, dev.read(&dev));
    receive(odometryPacket({}));
    EXPECT_EQ(RANGEFINDER_NO_NEW_DATA, dev.read(&dev));

    now += 23000;
    distance.current_distance = 104;
    distance.signal_quality = 0; // Unspecified quality, as when the MAVLink 2 extension is omitted.
    receive(distancePacket(distance));
    EXPECT_EQ(104, dev.read(&dev));
    EXPECT_EQ(RANGEFINDER_NO_NEW_DATA, dev.read(&dev));

    distance.signal_quality = 1; // MAVLink's explicitly invalid signal value.
    receive(distancePacket(distance));
    EXPECT_EQ(RANGEFINDER_OUT_OF_RANGE, dev.read(&dev));
    distance.signal_quality = 90;
    distance.current_distance = 1201;
    receive(distancePacket(distance));
    EXPECT_EQ(RANGEFINDER_OUT_OF_RANGE, dev.read(&dev));

    distance.current_distance = 105;
    distance.orientation = MAV_SENSOR_ROTATION_NONE;
    receive(distancePacket(distance));
    EXPECT_LT(dev.read(&dev), 0);
    distance.orientation = MAV_SENSOR_ROTATION_PITCH_270;
    distance.id = 1;
    receive(distancePacket(distance));
    EXPECT_LT(dev.read(&dev), 0);
    distance.id = 0;
    receive(distancePacket(distance));
    EXPECT_EQ(105, dev.read(&dev));

    receive(distancePacket(distance));
    now += 500000; // Even an unread sample must expire.
    EXPECT_EQ(RANGEFINDER_HARDWARE_FAILURE, dev.read(&dev));
    receive(distancePacket(distance));
    EXPECT_EQ(105, dev.read(&dev));
}

TEST_F(MicoVioTest, DecodesDistanceAndRecordsEveryWireByte)
{
    mavlink_distance_sensor_t d = {};
    d.time_boot_ms = 0xf1234567;
    d.min_distance = 10;
    d.max_distance = 2100;
    d.current_distance = 432;
    d.type = 1;
    d.id = 37;
    d.orientation = 25;
    d.covariance = 255;
    d.horizontal_fov = 0.3f;
    d.vertical_fov = 0.4f;
    d.quaternion[0] = -0.5f;
    d.quaternion[3] = 0.75f;
    d.signal_quality = 100;
    sender.current_tx_seq = 42;
    const auto bytes = distancePacket(d);
    receive({bytes.begin(), bytes.begin() + 10});
    ASSERT_EQ(nullptr, micoVioDistance());
    receive({bytes.begin() + 10, bytes.end()});
    const auto *sample = micoVioDistance();
    ASSERT_NE(nullptr, sample);
    EXPECT_EQ(0, std::memcmp(&d, &sample->message, MAVLINK_MSG_ID_DISTANCE_SENSOR_LEN));
    EXPECT_EQ(42, sample->info.systemId);
    EXPECT_EQ(191, sample->info.componentId);
    EXPECT_EQ(42, sample->info.sequence);
    EXPECT_EQ(now, sample->info.receivedAtUs);
    ASSERT_EQ(1u, recorded.size());
    EXPECT_EQ(bytes, recorded[0]);
    EXPECT_EQ(now, timestamps[0]);
    EXPECT_EQ(1u, micoVioGetStats()->distanceFrames);

    sender.flags = MAVLINK_STATUS_FLAG_OUT_MAVLINK1;
    const auto v1 = distancePacket(d);
    receive(v1);
    EXPECT_EQ(MAVLINK_MSG_ID_DISTANCE_SENSOR_MIN_LEN, micoVioDistance()->info.payloadLength);
    EXPECT_EQ(d.current_distance, micoVioDistance()->message.current_distance);
    EXPECT_EQ(0u, micoVioDistance()->message.signal_quality);
    EXPECT_FLOAT_EQ(0.0f, micoVioDistance()->message.horizontal_fov);
    ASSERT_EQ(2u, recorded.size());
    EXPECT_EQ(v1, recorded[1]);
}

TEST_F(MicoVioTest, DecodesOdometryCovariancesTimestampsAndTrimmedTails)
{
    mavlink_odometry_t o = {};
    o.time_usec = UINT64_C(1702150936123456);
    o.x = -6.25f; o.y = 3.5f; o.z = 0.25f;
    o.vx = -1.5f; o.vy = 2.5f; o.vz = 3.5f;
    o.q[0] = 0.5f; o.q[1] = 0.3f; o.q[2] = 0.1f; o.q[3] = -0.6f;
    o.rollspeed = 1.0f; o.pitchspeed = -2.0f; o.yawspeed = 3.0f;
    for (unsigned i = 0; i < 21; ++i) {
        o.pose_covariance[i] = 1.25f + i;
        o.velocity_covariance[i] = 4.25f - i;
    }
    o.pose_covariance[0] = std::numeric_limits<float>::quiet_NaN();
    o.frame_id = 20; o.child_frame_id = 12;
    o.reset_counter = 7; o.estimator_type = 3; o.quality = -1;
    const auto full = odometryPacket(o);
    receive(full);
    ASSERT_NE(nullptr, micoVioOdometry());
    EXPECT_EQ(0, std::memcmp(&o, &micoVioOdometry()->message, MAVLINK_MSG_ID_ODOMETRY_LEN));
    ASSERT_EQ(1u, recorded.size());
    EXPECT_EQ(full, recorded[0]);

    o = {};
    o.time_usec = 123;
    const auto trimmed = odometryPacket(o);
    ASSERT_EQ(1u, trimmed[1]);  // Legal MAVLink 2 core-field truncation.
    receive(trimmed);
    EXPECT_EQ(0, std::memcmp(&o, &micoVioOdometry()->message, MAVLINK_MSG_ID_ODOMETRY_LEN));
    EXPECT_EQ(1u, micoVioOdometry()->info.payloadLength);
    ASSERT_EQ(2u, recorded.size());
    EXPECT_EQ(trimmed, recorded[1]);
}

TEST_F(MicoVioTest, RejectsBadCrcAndRecoversMissingChecksumAndIdleFragment)
{
    mavlink_distance_sensor_t d = {};
    d.current_distance = 500;
    const auto good = distancePacket(d);
    auto bad = good;
    bad[10] ^= 0x30;
    receive(bad);
    EXPECT_TRUE(recorded.empty());
    EXPECT_EQ(nullptr, micoVioDistance());
    EXPECT_EQ(1u, micoVioGetStats()->frameErrors);
    receive({good.begin(), good.end() - 1});
    receive(good);
    ASSERT_EQ(1u, recorded.size());
    EXPECT_EQ(good, recorded.front());

    receive({good.begin(), good.begin() + 5});
    now += 30000;
    micoVioUpdate(now);
    receive(good);
    EXPECT_EQ(3u, micoVioGetStats()->frameErrors);
    ASSERT_EQ(2u, recorded.size());
    EXPECT_EQ(good, recorded.back());
}

TEST_F(MicoVioTest, BoundedReadsAndSequenceGapsIncludeOtherValidTraffic)
{
    input.resize(400, 0);
    micoVioUpdate(now);
    EXPECT_EQ(144u, input.size());
    micoVioUpdate(now);
    sender.current_tx_seq = 255;
    receive(distancePacket({}));
    mavlink_message_t heartbeat;
    mavlink_heartbeat_t h = {};
    mavlink_msg_heartbeat_encode_status(42, 191, &sender, &heartbeat, &h);
    receive(encode(heartbeat));
    ++sender.current_tx_seq;
    receive(distancePacket({}));
    EXPECT_EQ(2u, recorded.size());
    EXPECT_EQ(1u, micoVioGetStats()->sequenceGaps);
    EXPECT_EQ(0u, micoVioGetStats()->frameErrors);
}

TEST_F(MicoVioTest, NoSerialPortOrBusyPortLeavesReceiverDisabled)
{
    hasConfig = false;
    EXPECT_FALSE(micoVioInit());
    input.push_back(MAVLINK_STX);
    micoVioUpdate(now);
    EXPECT_EQ(1u, input.size());
    hasConfig = true;
    canOpen = false;
    EXPECT_FALSE(micoVioInit());
    EXPECT_FALSE(micoVioGetStats()->portOpen);
}

TEST_F(MicoVioTest, RetainsUntrimmedPayloadAndSignatureTrailer)
{
    mavlink_distance_sensor_t d = {};
    d.current_distance = 100;
    std::vector<uint8_t> full = distancePacket(d);
    ASSERT_LT(full[1], MAVLINK_MSG_ID_DISTANCE_SENSOR_LEN);
    full.resize(full.size() - 2); // Replace the CRC after padding the payload.
    full[1] = MAVLINK_MSG_ID_DISTANCE_SENSOR_LEN;
    full.resize(MAVLINK_NUM_HEADER_BYTES + MAVLINK_MSG_ID_DISTANCE_SENSOR_LEN, 0);
    uint16_t crc = crc_calculate(full.data() + 1, full.size() - 1);
    crc_accumulate(MAVLINK_MSG_ID_DISTANCE_SENSOR_CRC, &crc);
    full.push_back(crc & 0xff);
    full.push_back(crc >> 8);
    receive(full);
    ASSERT_EQ(1u, recorded.size());
    EXPECT_EQ(full, recorded[0]);
    EXPECT_EQ(d.current_distance, micoVioDistance()->message.current_distance);
    EXPECT_EQ(MAVLINK_MSG_ID_DISTANCE_SENSOR_LEN, micoVioDistance()->info.payloadLength);

    mavlink_signing_t signing = {};
    signing.flags = MAVLINK_SIGNING_FLAG_SIGN_OUTGOING;
    signing.timestamp = 0x123456789ab;
    signing.link_id = 8;
    sender.signing = &signing;
    const auto signedPacket = distancePacket(d);
    ASSERT_EQ(MAVLINK_IFLAG_SIGNED, signedPacket[2]);
    receive({signedPacket.begin(), signedPacket.end() - 1});
    EXPECT_EQ(1u, recorded.size());
    receive({signedPacket.back()});
    ASSERT_EQ(2u, recorded.size());
    EXPECT_EQ(signedPacket, recorded[1]);
}

TEST_F(MicoVioTest, RejectsMalformedLengthAndUnsupportedIncompatibilityFlags)
{
    // A CRC-correct MAVLink 1 frame must still carry the whole core payload.
    std::vector<uint8_t> frame = {MAVLINK_STX_MAVLINK1, 1, 15, 42, 191, MAVLINK_MSG_ID_DISTANCE_SENSOR, 0};
    uint16_t crc = crc_calculate(frame.data() + 1, frame.size() - 1);
    crc_accumulate(MAVLINK_MSG_ID_DISTANCE_SENSOR_CRC, &crc);
    frame.push_back(crc & 0xff);
    frame.push_back(crc >> 8);
    receive(frame);
    receive({MAVLINK_STX, 10, 0x80});
    EXPECT_EQ(2u, micoVioGetStats()->frameErrors);
    EXPECT_TRUE(recorded.empty());
    EXPECT_EQ(nullptr, micoVioDistance());
    receive(distancePacket({}));
    ASSERT_EQ(1u, recorded.size());
}
