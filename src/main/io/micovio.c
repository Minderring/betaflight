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

#include "common/maths.h"
#include "drivers/time.h"
#include "io/micovio.h"
#ifndef UNIT_TEST
#include "io/serial.h"
#ifdef USE_RANGEFINDER
#include "sensors/rangefinder.h"
#endif
#endif

#include "telemetry/mavlink_lib.h"

// 4 KiB ISR-fed lock-free ring buffer absorbs >180 ms of 921600-baud MicoVIO traffic
// (~22 KB/s combined #132 + #331) with exact hardware byte-arrival timestamps.
#define MICOVIO_RX_CAPACITY         4096U
#define MICOVIO_RX_MASK             (MICOVIO_RX_CAPACITY - 1U)
#define MICOVIO_RX_AFTER_DROP       0x100U
#define MICOVIO_RX_TASK_BUDGET      384U
#define MICOVIO_FRAME_GAP_US        20000
#define MICOVIO_TOF_MIN_CM          2U
#define MICOVIO_TOF_MAX_CM          1200U

static timeUs_t rxTime[MICOVIO_RX_CAPACITY];
static uint16_t rxData[MICOVIO_RX_CAPACITY];
static unsigned rxHead;
static unsigned rxTail;
static bool dropPending;

static mavlink_message_t message;
static mavlink_status_t parser;
static unsigned wireLength;
static timeUs_t lastByteUs;

static micoVioStats_t stats;
static micoVioObservation_t observation;
static void (*odometryObserver)(const micoVioObservation_t *);

static bool rangePending;
static bool rangeExpired;

typedef struct {
    bool used;
    uint8_t systemId;
    uint8_t componentId;
    uint8_t sequence;
    timeUs_t lastUs;
} micoVioSender_t;

static micoVioSender_t senders[4];

#ifndef UNIT_TEST
static serialPort_t *micoVioPort = NULL;

static void micoVioReceiveUartByte(uint16_t data, void *context)
{
    UNUSED(context);
    micoVioReceiveByte((uint8_t)data, microsISR());
}

static serialPortIdentifier_e micoVioResolveUart(void)
{
#ifdef USE_RANGEFINDER
    if (rangefinderConfig()->rangefinder_hardware == RANGEFINDER_MICOVIO
        && rangefinderConfig()->rangefinder_uart != SERIAL_PORT_NONE) {
        return (serialPortIdentifier_e)rangefinderConfig()->rangefinder_uart;
    }
#endif
#ifdef MICOVIO_UART
    return MICOVIO_UART;
#else
    return SERIAL_PORT_NONE;
#endif
}
#endif // !UNIT_TEST

void micoVioReceiveByte(uint8_t byte, timeUs_t rxTimeUs)
{
    ++stats.rxBytes;
    const unsigned head = __atomic_load_n(&rxHead, __ATOMIC_RELAXED);
    const unsigned next = (head + 1U) & MICOVIO_RX_MASK;
    if (next == __atomic_load_n(&rxTail, __ATOMIC_ACQUIRE)) {
        ++stats.rxOverruns;
        dropPending = true;
        return;
    }
    rxTime[head] = rxTimeUs;
    rxData[head] = (uint16_t)byte | (dropPending ? MICOVIO_RX_AFTER_DROP : 0U);
    dropPending = false;
    __atomic_store_n(&rxHead, next, __ATOMIC_RELEASE);
}

bool micoVioInit(void)
{
#ifndef UNIT_TEST
    if (micoVioPort != NULL) {
        closeSerialPort(micoVioPort);
        micoVioPort = NULL;
    }
#endif
    memset(&stats, 0, sizeof(stats));
    memset(&observation, 0, sizeof(observation));
    memset(&parser, 0, sizeof(parser));
    memset(senders, 0, sizeof(senders));
    rangePending = false;
    rangeExpired = false;
    wireLength = 0;
    lastByteUs = 0;
    rxHead = 0;
    rxTail = 0;
    dropPending = false;

#ifndef UNIT_TEST
    const serialPortIdentifier_e uartId = micoVioResolveUart();
    if (uartId != SERIAL_PORT_NONE) {
        micoVioPort = openSerialPort(uartId, FUNCTION_LIDAR, micoVioReceiveUartByte, NULL,
            MICOVIO_BAUDRATE, MODE_RX, SERIAL_NOT_INVERTED);
    }
    stats.portOpen = (micoVioPort != NULL);
#else
    stats.portOpen = true;
#endif
    return stats.portOpen;
}

bool micoVioEnsureInit(void)
{
    if (stats.portOpen) {
        return true;
    }
    return micoVioInit();
}

bool micoVioIsPortOpen(void)
{
    return stats.portOpen;
}

static void countSequence(timeUs_t nowUs)
{
    micoVioSender_t *slot = &senders[0];
    for (unsigned i = 0; i < ARRAYLEN(senders); i++) {
        micoVioSender_t *s = &senders[i];
        if (s->used && s->systemId == message.sysid && s->componentId == message.compid) {
            const uint8_t advance = (uint8_t)(message.seq - s->sequence);
            if (cmpTimeUs(nowUs, s->lastUs) < 1000000) {
                if (advance > 128 || advance == 0) {
                    return; // Late or duplicate; keep sequence baseline monotonic.
                }
                stats.sequenceGaps += (uint32_t)(advance - 1U);
            }
            slot = s;
            break;
        }
        if (!s->used || (slot->used && cmpTimeUs(nowUs, s->lastUs) > cmpTimeUs(nowUs, slot->lastUs))) {
            slot = s;
        }
    }
    *slot = (micoVioSender_t){
        .used = true,
        .systemId = message.sysid,
        .componentId = message.compid,
        .sequence = message.seq,
        .lastUs = nowUs,
    };
}

static void decodeOdometry(timeUs_t nowUs)
{
    mavlink_odometry_t o;
    mavlink_msg_odometry_decode(&message, &o);

    observation.odometryRxTimeUs = nowUs;
    observation.odometrySystem = message.sysid;
    observation.odometryComponent = message.compid;
    observation.odometryTimeUs = o.time_usec;
    observation.frameId = o.frame_id;
    observation.childFrameId = o.child_frame_id;
    observation.resetCounter = o.reset_counter;
    observation.quality = o.quality;

    observation.positionValid = false;
    observation.positionVarianceValid = false;
    observation.altitudeValid = false;
    observation.velocityValid = false;
    observation.yawValid = false;
    observation.northCm = NAN;
    observation.eastCm = NAN;
    observation.altitudeCm = NAN;
    observation.positionVarianceCm2 = NAN;
    observation.northVelocityCms = NAN;
    observation.eastVelocityCms = NAN;
    observation.yawDegrees = NAN;

    if (o.frame_id != MAV_FRAME_LOCAL_FRD || o.quality <= 0 || o.quality > 100) {
        return;
    }

    const float north = 100.0f * o.x;
    const float east = 100.0f * o.y;
    if (isfinite(north) && isfinite(east) && fabsf(north) <= 1e7f && fabsf(east) <= 1e7f) {
        observation.northCm = north;
        observation.eastCm = east;
        observation.positionValid = true;
    }

    const float covX = o.pose_covariance[0];
    const float covY = o.pose_covariance[6];
    if (isfinite(covX) && isfinite(covY) && covX > 0.0f && covY > 0.0f && covX <= 1e4f && covY <= 1e4f) {
        observation.positionVarianceCm2 = fmaxf(covX, covY) * 10000.0f;
        observation.positionVarianceValid = true;
    }

    const float altitudeCm = -100.0f * o.z;
    if (isfinite(altitudeCm) && fabsf(altitudeCm) <= 1e7f) {
        observation.altitudeCm = altitudeCm;
        observation.altitudeValid = true;
    }

    const float w = o.q[0];
    const float x = o.q[1];
    const float y = o.q[2];
    const float z = o.q[3];
    const float normSq = w * w + x * x + y * y + z * z;
    if (!isfinite(normSq) || normSq < 0.81f || normSq > 1.21f) {
        return;
    }

    // First two rows of BODY_FRD -> LOCAL_FRD rotation matrix.
    const float k = 2.0f / normSq;
    const float northForward = 1.0f - k * (y * y + z * z);
    const float eastForward = k * (x * y + w * z);
    if (northForward * northForward + eastForward * eastForward >= 1e-6f) {
        observation.yawDegrees = atan2f(eastForward, northForward) * (180.0f / M_PIf);
        observation.yawValid = true;
    }

    if (o.child_frame_id == MAV_FRAME_BODY_FRD) {
        const float vn = 100.0f * (northForward * o.vx + k * (x * y - w * z) * o.vy + k * (x * z + w * y) * o.vz);
        const float ve = 100.0f * (eastForward * o.vx + (1.0f - k * (x * x + z * z)) * o.vy + k * (y * z - w * x) * o.vz);
        if (isfinite(vn) && isfinite(ve)) {
            observation.northVelocityCms = vn;
            observation.eastVelocityCms = ve;
            observation.velocityValid = true;
        }
    }
}

static void decodeDistance(timeUs_t nowUs)
{
    mavlink_distance_sensor_t range;
    mavlink_msg_distance_sensor_decode(&message, &range);

    if (range.id != 0 || range.orientation != MAV_SENSOR_ROTATION_PITCH_270) {
        return;
    }

    if (observation.distanceReceived) {
        const int32_t deltaMs = (int32_t)(range.time_boot_ms - observation.distanceTimeMs);
        // A frozen timestamp cannot renew freshness; allow backwards jump only after timeout (sensor reboot).
        if (deltaMs == 0 || (deltaMs < 0 && cmpTimeUs(nowUs, observation.distanceRxTimeUs) < (timeDelta_t)MICOVIO_RANGE_TIMEOUT_US)) {
            return;
        }
    }

    observation.distanceCm = range.current_distance;
    observation.distanceTimeMs = range.time_boot_ms;
    observation.distanceRxTimeUs = nowUs;
    observation.distanceQuality = range.signal_quality;
    observation.distanceOrientation = range.orientation;
    observation.distanceMinCm = range.min_distance;
    observation.distanceMaxCm = range.max_distance;
    observation.distanceReceived = true;
    rangePending = true;
    rangeExpired = false;
}

micoVioRangeResult_e micoVioReadRange(timeUs_t nowUs, uint16_t *distanceCm, uint16_t *maxRangeCm, timeUs_t *sampleTimeUs)
{
    if (!observation.distanceReceived || rangeExpired) {
        return MICOVIO_RANGE_NO_UPDATE;
    }
    if (cmpTimeUs(nowUs, observation.distanceRxTimeUs) >= (timeDelta_t)MICOVIO_RANGE_TIMEOUT_US) {
        rangePending = false;
        rangeExpired = true;
        return MICOVIO_RANGE_STALE;
    }
    if (!rangePending) {
        return MICOVIO_RANGE_NO_UPDATE;
    }
    rangePending = false;

    if (maxRangeCm != NULL) {
        *maxRangeCm = observation.distanceMaxCm;
    }
    if (sampleTimeUs != NULL) {
        *sampleTimeUs = observation.distanceRxTimeUs;
    }

    // MAVLink signal_quality: 0 = unspecified, 1 = explicitly invalid, 2..100 = valid.
    if (observation.distanceQuality == 1 || observation.distanceQuality > 100
        || observation.distanceCm < MICOVIO_TOF_MIN_CM || observation.distanceCm > MICOVIO_TOF_MAX_CM
        || observation.distanceCm < observation.distanceMinCm || observation.distanceCm > observation.distanceMaxCm) {
        return MICOVIO_RANGE_INVALID;
    }

    if (distanceCm != NULL) {
        *distanceCm = observation.distanceCm;
    }
    return MICOVIO_RANGE_VALID;
}

void micoVioSetOdometryObserver(void (*observer)(const micoVioObservation_t *))
{
    odometryObserver = observer;
}

static bool isStartByte(uint8_t byte)
{
    return byte == MAVLINK_STX || byte == MAVLINK_STX_MAVLINK1;
}

static void abandonPartial(void)
{
    if (wireLength > 0) {
        ++stats.frameErrors;
        wireLength = 0;
        parser.parse_state = MAVLINK_PARSE_STATE_IDLE;
    }
}

static void acceptFrame(timeUs_t nowUs)
{
    ++stats.validFrames;
    countSequence(nowUs);
    switch (message.msgid) {
    case MAVLINK_MSG_ID_DISTANCE_SENSOR:
        decodeDistance(nowUs);
        ++stats.distanceFrames;
        break;
    case MAVLINK_MSG_ID_ODOMETRY:
        decodeOdometry(nowUs);
        if (odometryObserver != NULL) {
            odometryObserver(&observation);
        }
        ++stats.odometryFrames;
        break;
    default:
        break;
    }
}

static void parseByte(uint8_t byte, timeUs_t nowUs)
{
    if (wireLength > 0 && (cmpTimeUs(nowUs, lastByteUs) > MICOVIO_FRAME_GAP_US || wireLength >= MAVLINK_MAX_PACKET_LEN)) {
        abandonPartial();
    }
    if (wireLength == 0 && !isStartByte(byte)) {
        return;
    }
    lastByteUs = nowUs;
    ++wireLength;
    const uint8_t result = mavlink_frame_char_buffer(&message, &parser, byte, NULL, NULL);
    if (parser.parse_state != MAVLINK_PARSE_STATE_IDLE) {
        return;
    }
    if (result == MAVLINK_FRAMING_OK && message.len > 0) {
        acceptFrame(nowUs);
        wireLength = 0;
    } else {
        abandonPartial();
        if (isStartByte(byte)) {
            wireLength = 1;
            mavlink_frame_char_buffer(&message, &parser, byte, NULL, NULL);
        }
    }
}

void micoVioUpdate(timeUs_t nowUs)
{
    unsigned tail = __atomic_load_n(&rxTail, __ATOMIC_RELAXED);
    for (unsigned i = 0; i < MICOVIO_RX_TASK_BUDGET; i++) {
        if (tail == __atomic_load_n(&rxHead, __ATOMIC_ACQUIRE)) {
            if (wireLength > 0 && cmpTimeUs(nowUs, lastByteUs) > MICOVIO_FRAME_GAP_US) {
                abandonPartial();
            }
            break;
        }
        const uint16_t data = rxData[tail];
        const timeUs_t byteUs = rxTime[tail];
        tail = (tail + 1U) & MICOVIO_RX_MASK;
        __atomic_store_n(&rxTail, tail, __ATOMIC_RELEASE);
        if (data & MICOVIO_RX_AFTER_DROP) {
            abandonPartial();
        }
        parseByte((uint8_t)data, byteUs);
    }
}

const micoVioStats_t *micoVioGetStats(void)
{
    return &stats;
}

const micoVioObservation_t *micoVioGetObservation(void)
{
    return &observation;
}

#endif // USE_MICOVIO
