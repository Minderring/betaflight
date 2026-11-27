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

#include "common/time.h"

#ifdef USE_MICOVIO

#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wpedantic"
#include "common/mavlink.h"
#pragma GCC diagnostic pop

typedef struct {
    timeUs_t receivedAtUs; // FC time when the complete frame was decoded.
    uint8_t systemId;
    uint8_t componentId;
    uint8_t sequence;
    uint8_t payloadLength;
} micoVioFrameInfo_t;

typedef struct {
    micoVioFrameInfo_t info;
    mavlink_distance_sensor_t message;
} micoVioDistance_t;

typedef struct {
    micoVioFrameInfo_t info;
    mavlink_odometry_t message;
} micoVioOdometry_t;

// Coordinates relative to MicoVIO's own origin. Its fixed local X
// and Y serve as north and east respectively, with no geographic alignment.
typedef struct {
    float northCm;
    float eastCm;
    // Rotated ODOMETRY twist, for logging only. NAN when unusable.
    float northVelocityCms;
    float eastVelocityCms;
    float yawDeciDegrees; // Signed, clockwise from local X, within +/-1800.
    timeUs_t receivedAtUs; // FC reception time of this distinct observation.
    uint32_t referenceEpoch; // Changes on recovery, even if control missed the invalid frame.
    int8_t quality;
    uint8_t resetCounter;
    uint8_t sequence;
} micoVioHorizontal_t;

// These values are part of the Blackbox log format.
typedef enum {
    MICOVIO_HORIZONTAL_NO_DATA = 0,
    MICOVIO_HORIZONTAL_VALID,
    MICOVIO_HORIZONTAL_BAD_QUALITY,
    MICOVIO_HORIZONTAL_BAD_FRAME,
    MICOVIO_HORIZONTAL_BAD_DATA,
    MICOVIO_HORIZONTAL_RESET,
    MICOVIO_HORIZONTAL_STALE,
} micoVioHorizontalStatus_e;

typedef struct {
    uint32_t distanceFrames;
    uint32_t odometryFrames;
    uint32_t frameErrors;
    uint32_t sequenceGaps; // Inferred missing sequence numbers on the same sender stream.
#ifdef USE_MICOVIO_POSHOLD
    uint32_t horizontalQueueDrops; // Oldest pending poses displaced before the estimator ran.
#endif
    bool portOpen;
} micoVioStats_t;

bool micoVioInit(void);
void micoVioUpdate(timeUs_t currentTimeUs);
const micoVioStats_t *micoVioGetStats(void);
// Latest accepted sample in scheduler context, or NULL before the first sample.
const micoVioDistance_t *micoVioDistance(void);
const micoVioOdometry_t *micoVioOdometry(void);
// Always returns a snapshot pointer; only VALID has usable coordinates.
micoVioHorizontalStatus_e micoVioGetHorizontal(timeUs_t now, const micoVioHorizontal_t **sample);

#ifdef USE_MICOVIO_POSHOLD
// Consume each distinct pose once, oldest first. Invalidation discards pending poses.
bool micoVioPopHorizontal(micoVioHorizontal_t *out);
#endif

#endif // USE_MICOVIO
