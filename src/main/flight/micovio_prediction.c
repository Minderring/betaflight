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
#include "flight/imu.h"
#include "flight/micovio_prediction.h"
#include "sensors/acceleration.h"

// At 100 Hz this covers 50 ms of observation delay plus the 250 ms RX timeout.
#define IMU_HISTORY_LENGTH 40U

typedef struct {
    timeUs_t timeUs;
    vector2_t accel; // cm/s², Betaflight's horizontal E,N axes
    float heading;   // radians clockwise about the vertical, independent of HEADFREE
} imuSample_t;

static imuSample_t history[IMU_HISTORY_LENGTH];
static unsigned newest;
static unsigned count;

void micoVioResetImuHistory(void)
{
    count = 0;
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

static void recordImu(timeUs_t now)
{
    const float noseNorth = rMat.m[NWU_N][X];
    const float noseEast = -rMat.m[NWU_W][X];
    if (!acc.isAccelUpdatedAtLeastOnce || sq(noseNorth) + sq(noseEast) < 1e-6f) {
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
    imuSample_t *s = &history[newest];
    s->timeUs = now;
    s->heading = atan2_approx(noseEast, noseNorth);
    float up;
    getLinearAccelENU(&s->accel.v[ENU_E], &s->accel.v[ENU_N], &up);
    count = MIN(count + 1, IMU_HISTORY_LENGTH);
}

bool micoVioPredictHorizontal(timeUs_t now, const micoVioHorizontal_t *observation, positionEstimate3d_t *estimate, float *yawDeciDegrees)
{
    estimate->isValidXY = false;
    recordImu(now); // Keep history warm before mode entry and across VIO dropouts.
    if (!observation || !observation->positionRateValid || count < 2 || cmpTimeUs(now, observation->receivedAtUs) < 0) {
        return false;
    }
    const timeUs_t observedAt = observation->receivedAtUs - MICOVIO_OBSERVATION_DELAY_US;
    unsigned before = newest;
    unsigned remaining = count;
    while (cmpTimeUs(history[before].timeUs, observedAt) > 0) {
        if (--remaining == 0) {
            return false;
        }
        before = (before + IMU_HISTORY_LENGTH - 1) % IMU_HISTORY_LENGTH;
    }

    // Replay only the interval from this observation to this control tick.
    // A reused UART frame always starts again from its original state.
    const imuSample_t *left = &history[before];
    unsigned next = (before + 1) % IMU_HISTORY_LENGTH;
    const imuSample_t *right = &history[next];
    const float fraction = (float)cmpTimeUs(observedAt, left->timeUs) / cmpTimeUs(right->timeUs, left->timeUs);
    const float headingAtObservation = left->heading + fraction * wrapPi(right->heading - left->heading);
    vector2_t accel;
    for (unsigned i = 0; i < 2; i++) {
        accel.v[i] = left->accel.v[i] + fraction * (right->accel.v[i] - left->accel.v[i]);
    }
    vector2_t deltaPos = {0}, deltaVel = {0};
    timeUs_t from = observedAt;
    for (;;) {
        right = &history[next];
        const float dt = cmpTimeUs(right->timeUs, from) * 1e-6f;
        for (unsigned i = 0; i < 2; i++) {
            // Exact increments for linear acceleration between the IMU samples.
            deltaPos.v[i] += dt * (deltaVel.v[i] + dt * (2.0f * accel.v[i] + right->accel.v[i]) / 6.0f);
            deltaVel.v[i] += 0.5f * dt * (accel.v[i] + right->accel.v[i]);
        }
        if (next == newest) {
            break;
        }
        accel = right->accel;
        from = right->timeUs;
        next = (next + 1) % IMU_HISTORY_LENGTH;
    }

    // The two local north axes need not agree. Align them at the time of this
    // VIO sample. Use only the subsequent change in FC heading for current yaw.
    const float vioHeading = DECIDEGREES_TO_RADIANS(observation->yawDeciDegrees);
    const float headingOffset = wrapPi(vioHeading - headingAtObservation);
    float sinOffset, cosOffset;
    sincosf_approx(headingOffset, &sinOffset, &cosOffset);
    const float dt = cmpTimeUs(now, observedAt) * 1e-6f;
    // The velocity at the observation comes from the local position history.
    estimate->position.x = observation->eastCm + dt * observation->eastPositionRateCms + cosOffset * deltaPos.x + sinOffset * deltaPos.y;
    estimate->position.y = observation->northCm + dt * observation->northPositionRateCms + cosOffset * deltaPos.y - sinOffset * deltaPos.x;
    estimate->velocity.x = observation->eastPositionRateCms + cosOffset * deltaVel.x + sinOffset * deltaVel.y;
    estimate->velocity.y = observation->northPositionRateCms + cosOffset * deltaVel.y - sinOffset * deltaVel.x;
    *yawDeciDegrees = DEGREES_TO_DECIDEGREES(RADIANS_TO_DEGREES(wrapPi(history[newest].heading + headingOffset)));
    estimate->isValidXY = isFiniteFloat(estimate->position.x) && isFiniteFloat(estimate->position.y)
        && isFiniteFloat(estimate->velocity.x) && isFiniteFloat(estimate->velocity.y) && isFiniteFloat(*yawDeciDegrees);
    return estimate->isValidXY;
}

#endif
