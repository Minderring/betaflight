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
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this software. If not, see <http://www.gnu.org/licenses/>.
 */

#include "platform.h"

#if defined(USE_MICOVIO) && defined(USE_RANGEFINDER)
#include "common/utils.h"
#include "drivers/rangefinder/rangefinder_micovio.h"
#include "drivers/time.h"
#include "io/micovio.h"
#include "io/serial.h"

#define MICOVIO_TOF_MIN_CM 2
#define MICOVIO_TOF_MAX_CM 1200

static int32_t pendingDistanceCm = RANGEFINDER_NO_NEW_DATA;
static timeUs_t lastReceivedUs;
static timeUs_t sampleTimeUs;
static bool haveResponse;

void micoVioRangefinderReceive(const mavlink_distance_sensor_t *sample, timeUs_t receivedAtUs)
{
    // Select the built-in downward ToF on the dedicated MicoVIO port.
    if (sample->id != 0 || sample->type != MAV_DISTANCE_SENSOR_LASER || sample->orientation != MAV_SENSOR_ROTATION_PITCH_270) {
        return;
    }

    haveResponse = true;
    lastReceivedUs = receivedAtUs;
    const uint16_t distanceCm = sample->current_distance;
    // MAVLink quality 0 is unspecified (including MAVLink 1), and 1 denotes an invalid signal.
    if (sample->signal_quality == 1 || sample->signal_quality > 100
        || distanceCm < MICOVIO_TOF_MIN_CM || distanceCm > MICOVIO_TOF_MAX_CM
        || distanceCm < sample->min_distance || distanceCm > sample->max_distance) {
        pendingDistanceCm = RANGEFINDER_OUT_OF_RANGE;
    } else {
        pendingDistanceCm = distanceCm;
    }
}

static void micoVioRangefinderInit(rangefinderDev_t *dev)
{
    UNUSED(dev);
    pendingDistanceCm = RANGEFINDER_NO_NEW_DATA;
    haveResponse = false;
    sampleTimeUs = 0;
}

static int32_t micoVioRangefinderRead(rangefinderDev_t *dev)
{
    UNUSED(dev);
    if (haveResponse && micros() - lastReceivedUs >= RANGEFINDER_HARDWARE_TIMEOUT_MS * 1000U) {
        haveResponse = false;
        pendingDistanceCm = RANGEFINDER_NO_NEW_DATA;
        return RANGEFINDER_HARDWARE_FAILURE;
    }

    const int32_t distanceCm = pendingDistanceCm;
    if (distanceCm >= 0) {
        sampleTimeUs = lastReceivedUs;
    }
    pendingDistanceCm = RANGEFINDER_NO_NEW_DATA;
    return distanceCm;
}

bool micoVioRangefinderDetect(rangefinderDev_t *dev)
{
    // Sensor detection runs before the MicoVIO task opens its serial port.
    if (!findSerialPortConfig(FUNCTION_MICOVIO)) {
        return false;
    }
    *dev = (rangefinderDev_t) {
        .delayMs = 10,  // Poll faster than the 43 Hz ToF stream.
        .maxRangeCm = MICOVIO_TOF_MAX_CM,
        // The rangefinder layer halves this angle for its tilt limit (45 degrees).
        .detectionConeDeciDegrees = 900,
        .detectionConeExtendedDeciDegrees = 900,
        .init = micoVioRangefinderInit,
        .read = micoVioRangefinderRead,
        .sampleTimeUs = &sampleTimeUs,
    };
    return true;
}
#endif
