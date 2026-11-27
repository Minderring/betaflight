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

#include <math.h>
#include <string.h>

#include "platform.h"

#ifdef USE_MICOVIO

#include "blackbox/blackbox_micovio.h"
#include "common/encoding.h"
#include "common/maths.h"
#include "drivers/rangefinder/rangefinder_micovio.h"
#include "drivers/time.h"
#include "io/serial.h"
#include "io/micovio.h"

#define MICOVIO_RX_BUDGET 256
#define MICOVIO_FRAME_GAP_US 20000 // A full MAVLink frame takes about 3 ms at 921600 baud.
#define MICOVIO_ODOMETRY_TIMEOUT_US 250000 // Expected report interval is approximately 20 ms.
#define MICOVIO_POSITION_RATE_WARMUP_US 50000
#define MICOVIO_POSITION_RATE_TAU_S 0.10f
#define MICOVIO_POSITION_RATE_MAX_ACCEL_CMSS 980.665f

static serialPort_t *port;
// These are CPU-side copies, separate from the UART DMA receive buffer.
static FAST_DATA_ZERO_INIT mavlink_message_t message;
static FAST_DATA_ZERO_INIT mavlink_status_t parser;
static FAST_DATA_ZERO_INIT uint8_t wire[MAVLINK_MAX_PACKET_LEN];
static uint16_t wireLength;
static timeUs_t lastByteTimeUs;
static bool haveSequence;
static uint8_t lastSystemId, lastComponentId, lastSequence;
static micoVioDistance_t distance;
static micoVioOdometry_t odometry;
static micoVioHorizontal_t horizontal;
// The first pose during warmup, then the last pose used for differentiation.
static struct {
    uint64_t sensorTimeUs;
    timeUs_t receivedAtUs;
    float northCm;
    float eastCm;
} rateAnchor;
static micoVioHorizontalStatus_e horizontalStatus;
static uint32_t horizontalEpoch;
static bool haveHorizontalReference;
static uint8_t horizontalResetCounter;
static micoVioStats_t stats;

bool micoVioInit(void)
{
    if (port) {
        closeSerialPort(port);
    }
    parser = (mavlink_status_t){0};
    wireLength = 0;
    haveSequence = false;
    stats = (micoVioStats_t){0};
    distance.info.payloadLength = 0;
    odometry.info.payloadLength = 0;
    horizontal = (micoVioHorizontal_t){0};
    horizontalStatus = MICOVIO_HORIZONTAL_NO_DATA;
    haveHorizontalReference = false;

    const serialPortConfig_t *config = findSerialPortConfig(FUNCTION_MICOVIO);
    port = config ? openSerialPort(config->identifier, FUNCTION_MICOVIO, NULL, NULL,
        baudRates[BAUD_921600], MODE_RX, SERIAL_NOT_INVERTED) : NULL;
    stats.portOpen = port != NULL;
    return stats.portOpen;
}

static micoVioHorizontalStatus_e updateHorizontal(bool sourceChanged)
{
    const mavlink_odometry_t *o = &odometry.message;
    horizontal = (micoVioHorizontal_t) {
        .receivedAtUs = odometry.info.receivedAtUs,
        .sequence = odometry.info.sequence,
        .resetCounter = o->reset_counter,
        .quality = o->quality,
    };
    if (o->frame_id != MAV_FRAME_LOCAL_FRD) {
        return MICOVIO_HORIZONTAL_BAD_FRAME;
    }
    if (o->quality <= 0 || o->quality > 100) {
        return MICOVIO_HORIZONTAL_BAD_QUALITY;
    }
    if (!isFiniteFloat(o->x) || !isFiniteFloat(o->y)) {
        return MICOVIO_HORIZONTAL_BAD_DATA;
    }

    const float w = o->q[0], x = o->q[1], y = o->q[2], z = o->q[3];
    const float normSq = w * w + x * x + y * y + z * z;
    if (!isFiniteFloat(normSq) || normSq < 0.81f || normSq > 1.21f) { // Unit quaternion, allow modest scale error.
        return MICOVIO_HORIZONTAL_BAD_DATA;
    }

    // First two rows of the normalized quaternion's BODY_FRD -> LOCAL_FRD
    // rotation. The first column is the projection of the nose onto the floor.
    const float k = 2.0f / normSq;
    const float northForward = 1.0f - k * (y * y + z * z);
    const float eastForward = k * (x * y + w * z);
    if (northForward * northForward + eastForward * eastForward < 1e-6f) {
        return MICOVIO_HORIZONTAL_BAD_DATA; // Nose vertical: local heading is undefined.
    }
    const float northCm = o->x * 100.0f;
    const float eastCm = o->y * 100.0f;
    if (!isFiniteFloat(northCm) || !isFiniteFloat(eastCm)) {
        return MICOVIO_HORIZONTAL_BAD_DATA;
    }

    const bool referenceChanged = sourceChanged || (haveHorizontalReference && horizontalResetCounter != o->reset_counter);
    horizontalResetCounter = o->reset_counter;
    haveHorizontalReference = true;
    if (referenceChanged) {
        return MICOVIO_HORIZONTAL_RESET; // The next sample belongs to the new local reference.
    }
    horizontal.northCm = northCm;
    horizontal.eastCm = eastCm;
    horizontal.northVelocityCms = NAN;
    horizontal.eastVelocityCms = NAN;
    if (o->child_frame_id == MAV_FRAME_BODY_FRD && isFiniteFloat(o->vx) && isFiniteFloat(o->vy) && isFiniteFloat(o->vz)) {
        const float northRight = k * (x * y - w * z);
        const float northDown = k * (x * z + w * y);
        const float eastRight = 1.0f - k * (x * x + z * z);
        const float eastDown = k * (y * z - w * x);
        const float northVelocityCms = (northForward * o->vx + northRight * o->vy + northDown * o->vz) * 100.0f;
        const float eastVelocityCms = (eastForward * o->vx + eastRight * o->vy + eastDown * o->vz) * 100.0f;
        if (isFiniteFloat(northVelocityCms) && isFiniteFloat(eastVelocityCms)) {
            horizontal.northVelocityCms = northVelocityCms;
            horizontal.eastVelocityCms = eastVelocityCms;
        }
    }
    horizontal.yawDeciDegrees = DEGREES_TO_DECIDEGREES(RADIANS_TO_DEGREES(atan2f(eastForward, northForward)));
    return MICOVIO_HORIZONTAL_VALID;
}

static void setPositionRate(float north, float east, const micoVioHorizontal_t *previous, float dt)
{
    if (!isFiniteFloat(north) || !isFiniteFloat(east)) {
        return;
    }
    if (previous->positionRateValid) {
        // Limit the vector change from a single pose step, preserving direction.
        const float deltaNorth = north - previous->northPositionRateCms;
        const float deltaEast = east - previous->eastPositionRateCms;
        const float deltaSquared = sq(deltaNorth) + sq(deltaEast);
        if (!isFiniteFloat(deltaSquared)) {
            return; // Rebuild the baseline after numeric overflow.
        }
        const float limit = MICOVIO_POSITION_RATE_MAX_ACCEL_CMSS * dt;
        if (deltaSquared > sq(limit)) {
            const float scale = limit / sqrtf(deltaSquared);
            north = previous->northPositionRateCms + scale * deltaNorth;
            east = previous->eastPositionRateCms + scale * deltaEast;
        }
    }
    horizontal.northPositionRateCms = north;
    horizontal.eastPositionRateCms = east;
    horizontal.positionRateValid = true;
}

static void updatePositionRate(uint64_t sensorTime, const micoVioHorizontal_t *previous, bool newBaseline)
{
    if (!newBaseline) {
        const uint64_t elapsedUs = sensorTime ? sensorTime - rateAnchor.sensorTimeUs
            : (timeUs_t)(horizontal.receivedAtUs - rateAnchor.receivedAtUs);
        if (elapsedUs == 0 || (!previous->positionRateValid && elapsedUs < MICOVIO_POSITION_RATE_WARMUP_US)) {
            horizontal.northPositionRateCms = previous->northPositionRateCms;
            horizontal.eastPositionRateCms = previous->eastPositionRateCms;
            horizontal.positionRateValid = previous->positionRateValid;
            return;
        }
        // Initialize with the slope over the warmup interval. Subsequent steps
        // use a first-order filtered derivative with the actual observation dt.
        const float dt = (float)elapsedUs * 1e-6f;
        const float tau = previous->positionRateValid ? MICOVIO_POSITION_RATE_TAU_S : 0.0f;
        const float north = (horizontal.northCm - rateAnchor.northCm + tau * previous->northPositionRateCms) / (tau + dt);
        const float east = (horizontal.eastCm - rateAnchor.eastCm + tau * previous->eastPositionRateCms) / (tau + dt);
        setPositionRate(north, east, previous, dt);
    }
    rateAnchor.sensorTimeUs = sensorTime;
    rateAnchor.receivedAtUs = horizontal.receivedAtUs;
    rateAnchor.northCm = horizontal.northCm;
    rateAnchor.eastCm = horizontal.eastCm;
}

static void expireHorizontal(timeUs_t now)
{
    // Latch the timeout so wrap of the 32-bit FC clock cannot revive a sample.
    if (horizontalStatus != MICOVIO_HORIZONTAL_NO_DATA && cmpTimeUs(now, horizontal.receivedAtUs) >= MICOVIO_ODOMETRY_TIMEOUT_US) {
        horizontalStatus = MICOVIO_HORIZONTAL_STALE;
    }
}

static void acceptFrame(void)
{
    // Account for every valid message from this sender, including unlogged heartbeat frames.
    if (haveSequence && message.sysid == lastSystemId && message.compid == lastComponentId) {
        const uint8_t advance = message.seq - lastSequence;
        if (advance > 1 && advance <= 128) {
            stats.sequenceGaps += advance - 1;
        }
    }
    haveSequence = true;
    lastSystemId = message.sysid;
    lastComponentId = message.compid;
    lastSequence = message.seq;

    if (message.msgid != MAVLINK_MSG_ID_DISTANCE_SENSOR && message.msgid != MAVLINK_MSG_ID_ODOMETRY) {
        return;
    }
    // MAVLink 1 uses the fixed core length. MAVLink 2 may trim any trailing zero bytes,
    // including core fields, to a minimum of one byte. Later dialects may append fields.
    if (!message.len || (message.magic == MAVLINK_STX_MAVLINK1 && message.len != MAVLINK_MSG_ID_DISTANCE_SENSOR_MIN_LEN)) {
        stats.frameErrors++;
        return;
    }
    const micoVioFrameInfo_t info = {
        .receivedAtUs = micros(),
        .systemId = message.sysid,
        .componentId = message.compid,
        .sequence = message.seq,
        .payloadLength = message.len,
    };
    if (message.msgid == MAVLINK_MSG_ID_DISTANCE_SENSOR) {
        mavlink_msg_distance_sensor_decode(&message, &distance.message);
        distance.info = info;
        stats.distanceFrames++;
#ifdef USE_RANGEFINDER
        micoVioRangefinderReceive(&distance.message, info.receivedAtUs);
#endif
    } else {
        const bool senderChanged = odometry.info.payloadLength &&
            (info.systemId != odometry.info.systemId || info.componentId != odometry.info.componentId);
        const uint64_t previousSensorTime = odometry.info.payloadLength ? odometry.message.time_usec : 0;
        const uint8_t previousReset = odometry.message.reset_counter;
        const micoVioHorizontal_t previous = horizontal;
        mavlink_msg_odometry_decode(&message, &odometry.message);
        odometry.info = info;
        const uint64_t sensorTime = odometry.message.time_usec;
        const bool clockRestarted = sensorTime && sensorTime < previousSensorTime;
        expireHorizontal(info.receivedAtUs);
        micoVioHorizontalStatus_e status = updateHorizontal(senderChanged || clockRestarted);
        // Retransmitting one stamped observation cannot keep a frozen pose fresh.
        const bool duplicate = !senderChanged && sensorTime && sensorTime == previousSensorTime && previousReset == odometry.message.reset_counter;
        if (duplicate) {
            horizontal.receivedAtUs = previous.receivedAtUs;
            if (status == MICOVIO_HORIZONTAL_VALID && (horizontalStatus == MICOVIO_HORIZONTAL_STALE ||
                info.receivedAtUs - previous.receivedAtUs >= MICOVIO_ODOMETRY_TIMEOUT_US)) {
                status = MICOVIO_HORIZONTAL_STALE;
            }
        }
        if (status == MICOVIO_HORIZONTAL_VALID) {
            if (duplicate && horizontalStatus == MICOVIO_HORIZONTAL_VALID) {
                // A repeated stamp cannot revise the pose used for control.
                horizontal.northCm = previous.northCm;
                horizontal.eastCm = previous.eastCm;
                horizontal.yawDeciDegrees = previous.yawDeciDegrees;
            }
            const bool clockChanged = (sensorTime != 0) != (previousSensorTime != 0);
            const bool sensorGap = sensorTime > previousSensorTime && sensorTime - previousSensorTime >= MICOVIO_ODOMETRY_TIMEOUT_US;
            const bool newBaseline = horizontalStatus != MICOVIO_HORIZONTAL_VALID || clockChanged || sensorGap;
            updatePositionRate(sensorTime, &previous, newBaseline);
            if (newBaseline || (previous.positionRateValid && !horizontal.positionRateValid)) {
                ++horizontalEpoch;
            }
        }
        horizontal.referenceEpoch = horizontalEpoch;
        horizontalStatus = status;
        stats.odometryFrames++;
    }
    blackboxMicoVioLogPacket(info.receivedAtUs, wire, wireLength);
}

static bool startByte(uint8_t byte)
{
    return byte == MAVLINK_STX || byte == MAVLINK_STX_MAVLINK1;
}

static void receiveByte(uint8_t byte)
{
    if (wireLength >= sizeof(wire)) {
        // Never write past the frame buffer if the parser loses sync.
        parser.parse_state = MAVLINK_PARSE_STATE_IDLE;
        wireLength = 0;
        stats.frameErrors++;
    }
    if (!wireLength && !startByte(byte)) {
        return;
    }

    // Keep the original encoding, including untrimmed zeroes, CRC and any signature.
    wire[wireLength++] = byte;
    const uint8_t result = mavlink_frame_char_buffer(&message, &parser, byte, NULL, NULL);
    if (parser.parse_state != MAVLINK_PARSE_STATE_IDLE) {
        return;
    }
    if (result == MAVLINK_FRAMING_OK) {
        acceptFrame();
        wireLength = 0;
        return;
    }

    stats.frameErrors++;
    wireLength = 0;
    if (startByte(byte)) {
        // A missing final byte can make the next magic byte look like a bad CRC.
        wire[wireLength++] = byte;
        mavlink_frame_char_buffer(&message, &parser, byte, NULL, NULL);
    }
}

void micoVioUpdate(timeUs_t currentTimeUs)
{
    if (!port) {
        return;
    }
    expireHorizontal(currentTimeUs);
    uint32_t available = serialRxBytesWaiting(port);
    if (!available) {
        if (wireLength && cmpTimeUs(currentTimeUs, lastByteTimeUs) > MICOVIO_FRAME_GAP_US) {
            parser.parse_state = MAVLINK_PARSE_STATE_IDLE;
            wireLength = 0;
            stats.frameErrors++;
        }
        return;
    }

    if (available > MICOVIO_RX_BUDGET) {
        available = MICOVIO_RX_BUDGET;
    }
    lastByteTimeUs = currentTimeUs;
    while (available--) {
        receiveByte(serialRead(port));
    }
}

const micoVioDistance_t *micoVioDistance(void)
{
    return distance.info.payloadLength ? &distance : NULL;
}

const micoVioOdometry_t *micoVioOdometry(void)
{
    return odometry.info.payloadLength ? &odometry : NULL;
}

micoVioHorizontalStatus_e micoVioGetHorizontal(timeUs_t now, const micoVioHorizontal_t **sample)
{
    expireHorizontal(now);
    *sample = &horizontal;
    return horizontalStatus;
}

const micoVioStats_t *micoVioGetStats(void)
{
    return &stats;
}

#endif // USE_MICOVIO
