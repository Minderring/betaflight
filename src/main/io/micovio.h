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

typedef struct {
    uint32_t distanceFrames;
    uint32_t odometryFrames;
    uint32_t frameErrors;
    uint32_t sequenceGaps; // Inferred missing sequence numbers on the same sender stream.
    bool portOpen;
} micoVioStats_t;

bool micoVioInit(void);
void micoVioUpdate(timeUs_t currentTimeUs);
const micoVioStats_t *micoVioGetStats(void);
// Latest accepted sample in scheduler context, or NULL before the first sample.
const micoVioDistance_t *micoVioDistance(void);
const micoVioOdometry_t *micoVioOdometry(void);

#endif // USE_MICOVIO
