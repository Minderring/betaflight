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

#include "common/axis.h"
#include "common/vector.h"
#include "common/time.h"

#include "io/gps.h"

// Unified position estimate from Kalman-filter sensor fusion.
// GPS uses ENU relative to the armed origin. MicoVIO uses its own fixed local
// Y (east slot) and X (north slot), with its matching local yaw for control.
typedef struct positionEstimate3d_s {
    vector3_t position;        // cm, ENU
    vector3_t velocity;        // cm/s, ENU
    float trustXY;             // 0-1, derived from KF XY covariance
    float trustZ;              // 0-1, derived from KF Z covariance
    bool isValidXY;            // true if at least one XY measurement source active
    bool isValidZ;             // true if at least one Z measurement source active
} positionEstimate3d_t;

void getLinearAccelENU(float *accelEast, float *accelNorth, float *accelUp); // cm/s² in the FC earth frame
void positionEstimatorInit(void);
void positionEstimatorUpdate(void);
#ifdef USE_MICOVIO_POSHOLD
// Metadata for the current local-frame XY state returned by positionEstimatorGetEstimate().
bool positionEstimatorGetMicoVio(timeUs_t now, float *yawDeciDegrees, int *ageMs, uint32_t *epoch);
#endif

// Request XY fusion (normally automatic from armed state / sensors / modes).
// May re-initialize kfEast/kfNorth when transitioning to enabled; disabling stops prediction only.
void positionEstimatorEnableXY(bool enable);

// Read the unified estimate
const positionEstimate3d_t *positionEstimatorGetEstimate(void);
// For GPS rescue and geographic missions, even while a local visual hold is selected.
#ifdef USE_MICOVIO_POSHOLD
const positionEstimate3d_t *positionEstimatorGetNavigationEstimate(void);
#else
static inline const positionEstimate3d_t *positionEstimatorGetNavigationEstimate(void) { return positionEstimatorGetEstimate(); }
#endif

float positionEstimatorGetAltitudeCm(void);
float positionEstimatorGetAltitudeDerivative(void);
bool positionEstimatorIsValidXY(void);
bool positionEstimatorIsValidZ(void);
float positionEstimatorGetTrustXY(void);
// True when GPS has a fix and is not excluded by positionSource config.
// Use to decide whether heading validity is required before engaging position hold.
bool positionEstimatorIsHeadingRequired(void);

// Reset (e.g. on arm/disarm)
void positionEstimatorResetZ(void);
void positionEstimatorResetXY(void);

// Returns the GPS location captured when XY estimation became active (arm point).
// Returns false if no GPS origin has been captured yet.
bool positionEstimatorGetGpsOrigin(gpsLocation_t *out);
