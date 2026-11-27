/*
 * This file is part of Betaflight.
 *
 * Betaflight is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * Betaflight is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with Betaflight. If not, see <http://www.gnu.org/licenses/>.
 */

#pragma once

#include "flight/position_estimator.h"
#include "flight/position_filter.h"
#include "io/micovio.h"

#ifdef USE_MICOVIO_POSHOLD
#define MICOVIO_OBSERVATION_DELAY_US 50000 // Assumed state time = decoded frame time - configured delay.
#define MICOVIO_IMU_MAX_GAP_US 30000
#define MICOVIO_POSITION_VARIANCE_CM2 25.0f // Initial per-axis measurement noise (5 cm std dev).

void micoVioResetImuHistory(void);
void micoVioRecordImu(timeUs_t now, float accelEast, float accelNorth, float headingRad);
bool micoVioFusePosition(const micoVioHorizontal_t *observation, positionKalman_t *east, positionKalman_t *north, float qAccel);
bool micoVioProjectEstimate(const positionKalman_t *east, const positionKalman_t *north, positionEstimate3d_t *estimate, float *yawDeciDegrees);
#endif
