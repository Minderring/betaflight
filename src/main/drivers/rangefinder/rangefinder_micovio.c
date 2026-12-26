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

#include <limits.h>

#include "platform.h"

#if defined(USE_MICOVIO) && defined(USE_RANGEFINDER_MICOVIO)

#include "common/utils.h"
#include "drivers/rangefinder/rangefinder_micovio.h"
#include "drivers/time.h"
#include "io/micovio.h"

#define MICOVIO_RANGEFINDER_DEFAULT_MAX_CM  1200
#define MICOVIO_RANGEFINDER_POLL_MS         10

static void micoVioRangefinderInit(rangefinderDev_t *dev)
{
    UNUSED(dev);
}

static int32_t micoVioRangefinderRead(rangefinderDev_t *dev)
{
    uint16_t distanceCm = 0;
    uint16_t maxRangeCm = 0;
    timeUs_t sampleTimeUs = 0;

    const micoVioRangeResult_e result = micoVioReadRange(micros(), &distanceCm, &maxRangeCm, &sampleTimeUs);
    if (result == MICOVIO_RANGE_VALID || result == MICOVIO_RANGE_INVALID) {
        if (maxRangeCm > 0) {
            dev->maxRangeCm = (maxRangeCm > INT16_MAX) ? INT16_MAX : (int16_t)maxRangeCm;
        }
        return (result == MICOVIO_RANGE_VALID) ? (int32_t)distanceCm : RANGEFINDER_OUT_OF_RANGE;
    }
    return (result == MICOVIO_RANGE_STALE) ? RANGEFINDER_HARDWARE_FAILURE : RANGEFINDER_NO_NEW_DATA;
}

bool micoVioRangefinderDetect(rangefinderDev_t *dev)
{
    if (!micoVioEnsureInit()) {
        return false;
    }

    *dev = (rangefinderDev_t){
        .delayMs = MICOVIO_RANGEFINDER_POLL_MS, // Poll at 100 Hz; sensor streams at ~43 Hz.
        .maxRangeCm = MICOVIO_RANGEFINDER_DEFAULT_MAX_CM,
        // Detection cone is 90 deg -> maxTiltCos = cos(45 deg) = 0.707.
        .detectionConeDeciDegrees = 900,
        .detectionConeExtendedDeciDegrees = 900,
        .init = micoVioRangefinderInit,
        .update = NULL,
        .read = micoVioRangefinderRead,
    };
    return true;
}

#endif // USE_MICOVIO && USE_RANGEFINDER_MICOVIO
