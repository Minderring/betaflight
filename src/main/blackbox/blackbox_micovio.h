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

#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "platform.h"

typedef struct {
    uint32_t logNumber;
    uint32_t receivedPackets;
    uint32_t droppedPackets;   // Whole packets rejected before entering the FIFO.
    uint32_t writtenBytes;     // Bytes accepted by AFATFS.
    uint32_t abandonedBytes;   // Still in FIFO at a terminal error or shutdown deadline.
    uint32_t ioErrors;
    uint32_t bflDroppedBytes;
    uint16_t bflQueuedBytes;
    uint16_t bflPeakQueuedBytes;
    uint16_t queuedBytes;
    uint16_t peakQueuedBytes;
    bool active;
} blackboxMicoVioStats_t;

#if defined(USE_BLACKBOX) && defined(USE_SDCARD) && defined(USE_MICOVIO)
#define USE_MICOVIO_LOG

#include "io/asyncfatfs/asyncfatfs.h"

const blackboxMicoVioStats_t *blackboxMicoVioGetStats(void);
void blackboxMicoVioStart(void);
void blackboxMicoVioSetHeaderFlush(bool headerFlush);
void blackboxMicoVioSetLogNumber(uint32_t logNumber);
bool blackboxMicoVioWriteBfl(afatfsFilePtr_t logFile, const uint8_t *data, uint32_t length);
uint16_t blackboxMicoVioBflSpace(void);
void blackboxMicoVioStop(void);
bool blackboxMicoVioCanEnd(void);
void blackboxMicoVioPoll(void);
void blackboxMicoVioLogPacket(uint32_t rxTimeUs, const uint8_t *packet, uint16_t length);
#else
static inline void blackboxMicoVioPoll(void) {}
static inline void blackboxMicoVioLogPacket(uint32_t rxTimeUs, const uint8_t *packet, uint16_t length)
{
    (void)rxTimeUs;
    (void)packet;
    (void)length;
}
#endif
