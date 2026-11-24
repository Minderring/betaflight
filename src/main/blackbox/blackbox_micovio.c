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

#include "platform.h"

#include "blackbox_micovio.h"

#ifdef USE_MICOVIO_LOG
#include <string.h>

#include "common/maths.h"
#include "common/printf.h"
#include "drivers/time.h"
#include "io/asyncfatfs/asyncfatfs.h"
#include "io/micovio.h"

// Standard MAVLink tlog records: big-endian FC uptime in microseconds, then an
// unmodified wire packet. .TLM keeps the name compatible with AFATFS 8.3.
#define MICO_VIO_QUEUE_SIZE 32768U
#define BFL_QUEUE_SIZE 16384U
#define MICO_VIO_WRITE_CHUNK 512U
#define MICO_VIO_SHUTDOWN_MS 2000U

// AFATFS copies this staging buffer into its SD DMA cache. Keep it in CPU RAM.
static FAST_DATA_ZERO_INIT uint8_t queue[MICO_VIO_QUEUE_SIZE];
static FAST_DATA_ZERO_INIT uint8_t bflQueue[BFL_QUEUE_SIZE];
static uint16_t bflReadPosition;
static afatfsFilePtr_t bflFile;
static uint16_t writePosition;
static uint16_t readPosition;
static blackboxMicoVioStats_t stats;
static afatfsFilePtr_t file;
static bool opening;
static bool closing;
static bool headerFlush;
static bool retireFile;
static bool draining;
static bool failed;
static timeMs_t stoppedAt;
static timeMs_t lastOpenAttempt;
static bool retryOpen;
static bool summaryQueued;
static uint32_t startFrameErrors;
static uint32_t startSequenceGaps;
static uint32_t stopFrameErrors;
static uint32_t stopSequenceGaps;
static uint64_t stopTimeUs;

// millis() advances through a micros() wrap. Polling also extends millis()
// across its own wrap and handles long periods with no incoming packets.
static uint32_t lastMillis;
static uint64_t uptimeMs;
static uint64_t currentUptimeMs(void)
{
    uint32_t now = millis();
    uptimeMs += (uint32_t)(now - lastMillis);
    lastMillis = now;
    return uptimeMs;
}

const blackboxMicoVioStats_t *blackboxMicoVioGetStats(void)
{
    return &stats;
}

uint16_t blackboxMicoVioBflSpace(void)
{
    return BFL_QUEUE_SIZE - stats.bflQueuedBytes;
}

// Return true when this paired session owns the BFL byte stream. AFATFS can
// accept zero or part of a write while it allocates or links a new extent.
bool blackboxMicoVioWriteBfl(afatfsFilePtr_t logFile, const uint8_t *data, uint32_t length)
{
    if (!stats.active && !draining) {
        return false;
    }

    uint16_t accepted = logFile ? MIN(length, (uint32_t)blackboxMicoVioBflSpace()) : 0;
    if (accepted) {
        bflFile = logFile;
        uint16_t pos = (bflReadPosition + stats.bflQueuedBytes) % BFL_QUEUE_SIZE;
        if (accepted == 1) {
            bflQueue[pos] = *data;
        } else {
            uint16_t first = MIN((uint32_t)accepted, BFL_QUEUE_SIZE - pos);
            memcpy(bflQueue + pos, data, first);
            memcpy(bflQueue, data + first, accepted - first);
        }
        stats.bflQueuedBytes += accepted;
        stats.bflPeakQueuedBytes = MAX(stats.bflPeakQueuedBytes, stats.bflQueuedBytes);
    }
    stats.bflDroppedBytes += length - accepted;
    return true;
}

static void drainBfl(void)
{
    uint32_t length = MIN((uint32_t)stats.bflQueuedBytes, BFL_QUEUE_SIZE - bflReadPosition);
    length = MIN(length, MICO_VIO_WRITE_CHUNK);
    uint32_t written = afatfs_fwrite(bflFile, bflQueue + bflReadPosition, length);
    bflReadPosition = (bflReadPosition + written) % BFL_QUEUE_SIZE;
    stats.bflQueuedBytes -= written;
}

static void queueBytes(const uint8_t *data, uint16_t length)
{
    uint16_t first = MIN((uint32_t)length, MICO_VIO_QUEUE_SIZE - writePosition);
    memcpy(queue + writePosition, data, first);
    memcpy(queue, data + first, length - first);
    writePosition = (writePosition + length) % MICO_VIO_QUEUE_SIZE;
    stats.queuedBytes += length;
}

static uint64_t extendTimeUs(uint32_t rxTimeUs)
{
    uint64_t baseUs = currentUptimeMs() * 1000;
    return baseUs + (int32_t)(rxTimeUs - (uint32_t)baseUs);
}

static void queueRecord(uint64_t timeUs, const uint8_t *packet, uint16_t length)
{
    uint8_t stamp[8];
    for (int i = sizeof(stamp) - 1; i >= 0; i--) {
        stamp[i] = (uint8_t)timeUs;
        timeUs >>= 8;
    }
    queueBytes(stamp, sizeof(stamp));
    queueBytes(packet, length);
    stats.peakQueuedBytes = MAX(stats.peakQueuedBytes, stats.queuedBytes);
}

void blackboxMicoVioLogPacket(uint32_t rxTimeUs, const uint8_t *packet, uint16_t length)
{
    if (!stats.active) {
        return;
    }
    stats.receivedPackets++;
    if (failed || sizeof(uint64_t) + length > MICO_VIO_QUEUE_SIZE - stats.queuedBytes) {
        stats.droppedPackets++;
        return;
    }
    queueRecord(extendTimeUs(rxTimeUs), packet, length);
}

void blackboxMicoVioStart(void)
{
    if (!micoVioGetStats()->portOpen) {
        return;
    }
    stats = (blackboxMicoVioStats_t){ .active = true };
    readPosition = writePosition = 0;
    bflReadPosition = 0;
    bflFile = NULL;
    startFrameErrors = micoVioGetStats()->frameErrors;
    startSequenceGaps = micoVioGetStats()->sequenceGaps;
    summaryQueued = false;
    retryOpen = false;
    draining = false;
    failed = false;
}

void blackboxMicoVioSetHeaderFlush(bool hold)
{
    headerFlush = hold;
}

void blackboxMicoVioSetLogNumber(uint32_t logNumber)
{
    if (stats.active || draining) {
        stats.logNumber = logNumber;
    }
}

void blackboxMicoVioStop(void)
{
    if (stats.active) {
        stats.active = false;
        draining = true;
        stoppedAt = millis();
        stopTimeUs = extendTimeUs(micros());
        stopFrameErrors = micoVioGetStats()->frameErrors - startFrameErrors;
        stopSequenceGaps = micoVioGetStats()->sequenceGaps - startSequenceGaps;
    }
}

static void abandonPending(void)
{
    if (!failed) {
        stats.ioErrors++;
    }
    stats.abandonedBytes += stats.queuedBytes;
    stats.queuedBytes = 0;
    stats.bflDroppedBytes += stats.bflQueuedBytes;
    stats.bflQueuedBytes = 0;
    bflFile = NULL;
    readPosition = writePosition;
    failed = true;
    draining = false;
    retireFile = opening || closing || file;
}

bool blackboxMicoVioCanEnd(void)
{
    if (draining && millis() - stoppedAt >= MICO_VIO_SHUTDOWN_MS) {
        abandonPending();
    }
    return !draining;
}

static void fileOpened(afatfsFilePtr_t opened)
{
    opening = false;
    file = opened;
    if (!file && !retireFile) {
        stats.ioErrors++;
        retryOpen = true;
        lastOpenAttempt = millis();
    }
}

static void fileClosed(void)
{
    closing = false;
}

static bool closeFile(void)
{
    if (file) {
        closing = true;
        if (!afatfs_fclose(file, fileClosed)) {
            closing = false;
            return false;
        }
        file = NULL;
    }
    return !closing;
}

// STATUSTEXT keeps the entire file readable by standard MAVLink tlog tools.
// Sequence counters here are private to the recorder component.
static void queueSummary(void)
{
    mavlink_status_t status = { 0 };
    mavlink_message_t message;
    uint8_t packet[MAVLINK_MSG_ID_STATUSTEXT_LEN + MAVLINK_NUM_NON_PAYLOAD_BYTES];
    char text[MAVLINK_MSG_STATUSTEXT_FIELD_TEXT_LEN] = { 0 };
    tfp_sprintf(text, "MVIO1 RX %u DROP %u", (unsigned)stats.receivedPackets, (unsigned)stats.droppedPackets);
    mavlink_msg_statustext_pack_status(1, MAV_COMP_ID_LOG, &status, &message, MAV_SEVERITY_INFO, text, 0, 0);
    queueRecord(stopTimeUs, packet, mavlink_msg_to_send_buffer(packet, &message));
    memset(text, 0, sizeof(text));
    tfp_sprintf(text, "MVIO1 END ERR %u GAP %u", (unsigned)stopFrameErrors, (unsigned)stopSequenceGaps);
    mavlink_msg_statustext_pack_status(1, MAV_COMP_ID_LOG, &status, &message, MAV_SEVERITY_INFO, text, 0, 0);
    queueRecord(stopTimeUs, packet, mavlink_msg_to_send_buffer(packet, &message));
    summaryQueued = true;
}

void blackboxMicoVioPoll(void)
{
    currentUptimeMs();
    if (draining && blackboxMicoVioCanEnd()) {
        return;
    }
    if ((stats.active || draining) && (afatfs_isFull() || afatfs_getFilesystemState() == AFATFS_FILESYSTEM_STATE_FATAL)) {
        // Release both streams even when a stalled BFL write has priority.
        abandonPending();
    }
    if (stats.bflQueuedBytes) {
        drainBfl();
        if (stats.bflQueuedBytes) {
            // Allow SD I/O to progress before spending more cache on telemetry.
            return;
        }
    }
    if (retireFile) {
        // An old open may complete after a failed session. Never put bytes
        // from the next flight into its file.
        if (!opening && closeFile()) {
            retireFile = false;
        }
        return;
    }
    if (!stats.active && !draining) {
        return;
    }
    if (draining) {
        if (!stats.queuedBytes && !opening) {
            if (!failed && !summaryQueued && stats.logNumber) {
                queueSummary();
            } else {
                if (closeFile()) {
                    draining = false;
                }
                return;
            }
        }
    }
    if (!stats.queuedBytes || opening || failed || (stats.active && headerFlush)) {
        return;
    }
    if (!file) {
        if (!stats.logNumber || (retryOpen && millis() - lastOpenAttempt < 100)) {
            return;
        }
        if (stats.logNumber > 99999) {
            abandonPending();
            return;
        }
        char name[] = "LOG00000.TLM";
        uint32_t number = stats.logNumber;
        for (int i = 7; i >= 3; i--) {
            name[i] = '0' + number % 10;
            number /= 10;
        }
        opening = true; // The callback may run before fopen returns.
        afatfs_fopen(name, "ap", fileOpened);
        return;
    }

    // Keep two free cache sectors for ongoing BFL writes. After disarm the
    // recorder can use every available sector to finish draining.
    if (stats.active && afatfs_getFreeBufferSpace() < 3 * MICO_VIO_WRITE_CHUNK) {
        return;
    }
    uint32_t length = MIN((uint32_t)stats.queuedBytes, MICO_VIO_QUEUE_SIZE - readPosition);
    length = MIN(length, MICO_VIO_WRITE_CHUNK);
    uint32_t written = afatfs_fwrite(file, queue + readPosition, length);
    readPosition = (readPosition + written) % MICO_VIO_QUEUE_SIZE;
    stats.queuedBytes -= written;
    stats.writtenBytes += written;
}

#endif // USE_MICOVIO_LOG
