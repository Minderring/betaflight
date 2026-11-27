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

#include "platform.h"

#ifdef USE_MICOVIO_POSHOLD

#include "common/encoding.h"
#include "flight/micovio_prediction.h"

// At 100 Hz this spans both the fixed lag and the 250 ms input timeout.
#define IMU_HISTORY_LENGTH 40U
#define OBSERVATION_WARMUP_US 50000
#define INITIAL_VELOCITY_VARIANCE 10000.0f // Unknown starting velocity, 100 cm/s standard deviation.

typedef struct {
    timeUs_t timeUs;
    vector2_t accel; // FC earth-frame horizontal acceleration (E,N), cm/s²
    float heading;   // radians clockwise from the FC north axis
} imuSample_t;

static imuSample_t history[IMU_HISTORY_LENGTH];
static unsigned newest;
static unsigned count;

// The estimator's local East and North filters hold the posterior at fusedAt.
// All position observations are consumed exactly once, in receive-time order.
static bool initialized;
static bool velocityReady;
static uint32_t epoch;
static timeUs_t initializedAt;
static timeUs_t fusedAt;
static float headingOffset; // VIO local north minus FC north, expressed as yaw offset
static float sinOffset;
static float cosOffset;

void micoVioResetImuHistory(void)
{
    count = 0;
    initialized = false;
}

static float wrapPi(float angle)
{
    if (angle > M_PIf) {
        return angle - 2.0f * M_PIf;
    }
    if (angle < -M_PIf) {
        return angle + 2.0f * M_PIf;
    }
    return angle;
}

void micoVioRecordImu(timeUs_t now, float accelEast, float accelNorth, float headingRad)
{
    if (!isFiniteFloat(accelEast) || !isFiniteFloat(accelNorth) || !isFiniteFloat(headingRad)) {
        micoVioResetImuHistory();
        return;
    }
    if (count) {
        const timeDelta_t elapsed = cmpTimeUs(now, history[newest].timeUs);
        if (!elapsed) {
            return;
        }
        if (elapsed < 0 || elapsed > MICOVIO_IMU_MAX_GAP_US) {
            micoVioResetImuHistory();
        }
    }
    newest = (newest + 1) % IMU_HISTORY_LENGTH;
    history[newest] = (imuSample_t){ .timeUs = now, .accel = {{accelEast, accelNorth}}, .heading = headingRad };
    count = MIN(count + 1, IMU_HISTORY_LENGTH);
}

// Find the IMU sample at or immediately before a time in the buffer.
static bool findSample(timeUs_t time, unsigned *index)
{
    if (!count || cmpTimeUs(time, history[newest].timeUs) > 0) {
        return false;
    }
    unsigned i = newest;
    for (unsigned n = 0; n < count; n++) {
        if (cmpTimeUs(time, history[i].timeUs) >= 0) {
            *index = i;
            return true;
        }
        i = (i + IMU_HISTORY_LENGTH - 1) % IMU_HISTORY_LENGTH;
    }
    return false;
}

static float intervalFraction(timeUs_t time, const imuSample_t *left, const imuSample_t *right)
{
    return (float)cmpTimeUs(time, left->timeUs) / cmpTimeUs(right->timeUs, left->timeUs);
}

// Advance state AND covariance across the actual IMU intervals. Split intervals
// at observation boundaries, linearly interpolating acceleration within each.
static bool predictTo(positionKalman_t *east, positionKalman_t *north, timeUs_t from, timeUs_t to)
{
    unsigned i;
    if (!findSample(from, &i) || cmpTimeUs(to, from) < 0) {
        return false;
    }
    while (cmpTimeUs(to, from) > 0) {
        const imuSample_t *left = &history[i];
        i = (i + 1) % IMU_HISTORY_LENGTH;
        const imuSample_t *right = &history[i];
        const timeUs_t end = cmpTimeUs(to, right->timeUs) < 0 ? to : right->timeUs;
        const float middle = 0.5f * (intervalFraction(from, left, right) + intervalFraction(end, left, right));
        const float accE = left->accel.x + middle * (right->accel.x - left->accel.x);
        const float accN = left->accel.y + middle * (right->accel.y - left->accel.y);
        const float dt = cmpTimeUs(end, from) * 1e-6f;
        kalmanPredict(east, dt, cosOffset * accE + sinOffset * accN);
        kalmanPredict(north, dt, cosOffset * accN - sinOffset * accE);
        from = end;
    }
    return true;
}

bool micoVioFusePosition(const micoVioHorizontal_t *observation, positionKalman_t *east, positionKalman_t *north, float qAccel)
{
    const timeUs_t observedAt = observation->receivedAtUs - MICOVIO_OBSERVATION_DELAY_US;
    unsigned before;
    if (!count || cmpTimeUs(history[newest].timeUs, observation->receivedAtUs) < 0 || !findSample(observedAt, &before)) {
        return false;
    }

    if (initialized && epoch == observation->referenceEpoch) {
        if (cmpTimeUs(observedAt, fusedAt) < 0) {
            return false;
        }
        initialized = predictTo(east, north, fusedAt, observedAt);
    } else {
        initialized = false;
    }

    if (initialized) {
        kalmanUpdatePosition(east, observation->eastCm, MICOVIO_POSITION_VARIANCE_CM2);
        kalmanUpdatePosition(north, observation->northCm, MICOVIO_POSITION_VARIANCE_CM2);
        velocityReady |= cmpTimeUs(observedAt, initializedAt) >= OBSERVATION_WARMUP_US;
    } else {
        // First pose anchors an unknown-speed state. Subsequent position residuals
        // constrain velocity via the upstream filter's position/velocity covariance.
        kalmanInit(east, observation->eastCm, 0.0f, MICOVIO_POSITION_VARIANCE_CM2, INITIAL_VELOCITY_VARIANCE, qAccel);
        kalmanInit(north, observation->northCm, 0.0f, MICOVIO_POSITION_VARIANCE_CM2, INITIAL_VELOCITY_VARIANCE, qAccel);
        initializedAt = observedAt;
        velocityReady = false;
        initialized = true;
        epoch = observation->referenceEpoch;
    }

    const imuSample_t *left = &history[before];
    float heading = left->heading;
    if (before != newest) {
        const imuSample_t *right = &history[(before + 1) % IMU_HISTORY_LENGTH];
        heading += intervalFraction(observedAt, left, right) * wrapPi(right->heading - left->heading);
    }
    headingOffset = wrapPi(DECIDEGREES_TO_RADIANS(observation->yawDeciDegrees) - heading);
    sincosf_approx(headingOffset, &sinOffset, &cosOffset);
    fusedAt = observedAt;
    return true;
}

bool micoVioProjectEstimate(const positionKalman_t *east, const positionKalman_t *north, positionEstimate3d_t *estimate, float *yawDeciDegrees)
{
    if (!initialized || !velocityReady) {
        return false;
    }
    // Keep the historical posterior intact. Control always reads the state at
    // the newest IMU time, including any residual corrected at the fusion horizon.
    positionKalman_t currentEast = *east;
    positionKalman_t currentNorth = *north;
    if (!predictTo(&currentEast, &currentNorth, fusedAt, history[newest].timeUs)) {
        return false;
    }
    *yawDeciDegrees = DEGREES_TO_DECIDEGREES(RADIANS_TO_DEGREES(wrapPi(history[newest].heading + headingOffset)));
    if (!isFiniteFloat(currentEast.x[0]) || !isFiniteFloat(currentEast.x[1])
        || !isFiniteFloat(currentNorth.x[0]) || !isFiniteFloat(currentNorth.x[1]) || !isFiniteFloat(*yawDeciDegrees)) {
        initialized = false;
        return false;
    }
    estimate->position.x = kalmanGetPosition(&currentEast);
    estimate->position.y = kalmanGetPosition(&currentNorth);
    estimate->velocity.x = kalmanGetVelocity(&currentEast);
    estimate->velocity.y = kalmanGetVelocity(&currentNorth);
    const float xyVariance = 0.5f * (kalmanGetPositionVariance(&currentEast) + kalmanGetPositionVariance(&currentNorth));
    estimate->trustXY = 1.0f / (1.0f + xyVariance / 10000.0f);
    return true;
}

#endif
