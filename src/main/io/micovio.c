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

#include <string.h>

#include "platform.h"

#ifdef USE_MICOVIO

#include "blackbox/blackbox_micovio.h"
#include "drivers/rangefinder/rangefinder_micovio.h"
#include "drivers/time.h"
#include "io/serial.h"
#include "io/micovio.h"

#define MICOVIO_RX_BUDGET 256
#define MICOVIO_FRAME_GAP_US 20000 // A full MAVLink frame takes about 3 ms at 921600 baud.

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

    const serialPortConfig_t *config = findSerialPortConfig(FUNCTION_MICOVIO);
    port = config ? openSerialPort(config->identifier, FUNCTION_MICOVIO, NULL, NULL,
        baudRates[BAUD_921600], MODE_RX, SERIAL_NOT_INVERTED) : NULL;
    stats.portOpen = port != NULL;
    return stats.portOpen;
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
        mavlink_msg_odometry_decode(&message, &odometry.message);
        odometry.info = info;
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

const micoVioStats_t *micoVioGetStats(void)
{
    return &stats;
}

#endif // USE_MICOVIO
