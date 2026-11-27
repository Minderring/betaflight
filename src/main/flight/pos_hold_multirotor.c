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

#ifndef USE_WING

#ifdef USE_POSITION_HOLD

#include "math.h"
#include "build/debug.h"
#include "common/maths.h"

#include "config/config.h"
#include "fc/core.h"
#include "fc/runtime_config.h"
#include "fc/rc.h"
#include "flight/autopilot.h"
#include "flight/failsafe.h"
#include "flight/imu.h"
#include "flight/position.h"
#include "flight/position_estimator.h"
#include "rx/rx.h"

#ifdef USE_MICOVIO_POSHOLD
#include "drivers/time.h"
#include "fc/rc_modes.h"
#include "flight/micovio_prediction.h"
#endif

#include "pg/pos_hold.h"
#include "pos_hold.h"

typedef struct posHoldState_s {
    bool isEnabled;
    bool isControlOk;
    bool areSensorsOk;
    float deadband;
#ifdef USE_MICOVIO_POSHOLD
    bool usingMicoVio;
    uint32_t referenceEpoch;
#endif
} posHoldState_t;

static posHoldState_t posHold;

#ifdef USE_MICOVIO_POSHOLD
static struct {
    positionEstimate3d_t estimate;
    float yawDeciDegrees;
    int ageMs;
    timeUs_t updatedAtUs;
    uint32_t epoch;
} predictedVio;

bool posHoldGetVioPrediction(positionEstimate3d_t *est, float *yawDeciDegrees, int *ageMs)
{
    if (!predictedVio.estimate.isValidXY) {
        return false;
    }
    *est = predictedVio.estimate;
    *yawDeciDegrees = predictedVio.yawDeciDegrees;
    *ageMs = predictedVio.ageMs;
    return true;
}
#endif

void posHoldInit(void)
{
#ifdef USE_MICOVIO_POSHOLD
    predictedVio.estimate.isValidXY = false;
#endif
    posHold.deadband = posHoldConfig()->deadband * 0.01f;
}

static bool posHoldSticksActive(void)
{
    if (failsafeIsActive()) {
        return false;
    }
    return (getRcDeflectionAbs(FD_ROLL) > posHold.deadband) || (getRcDeflectionAbs(FD_PITCH) > posHold.deadband);
}

static bool sensorsOk(void)
{
    // Optical flow position hold is heading-agnostic: the same yaw is used
    // to project flow into ENU and to rotate the correction back to body
    // frame, so a heading error cancels. GPS-assisted hold is not: GPS
    // provides absolute ENU measurements and a bad yaw in the body-frame
    // correction rotation will cause a flyaway.
    // Use the runtime GPS state (fix present + config allows GPS) rather than
    // the configured source alone, so AUTO mode with no GPS hardware correctly

    if (!positionEstimatorIsValidXY()) {
        return false; // always need valid XY data, can be optical only
    }

    if (positionEstimatorIsHeadingRequired()) {
        return imuIsHeadingValid(); // if heading is essential (ie no optical flow), pass or fail based on whether or not heading exists.
    } else {
        return true; // if no heading is needed, we don't care about it (optical flow situation)
    }
}

static void clearPositionAngles(void)
{
    for (unsigned i = 0; i < RP_AXIS_COUNT; i++) {
        autopilotAngle[i] = 0.0f;
    }
}

#ifdef USE_MICOVIO_POSHOLD
static void releaseMicoVioAngles(void)
{
    clearPositionAngles();
    // Keep the recorded earth-frame effort and body targets consistent with
    // the actual handback. Status -1 identifies unavailable/inactive output.
    for (unsigned i = 0; i < 6; i++) {
        DEBUG_SET(DEBUG_AUTOPILOT_STOP, i, 0);
    }
    DEBUG_SET(DEBUG_AUTOPILOT_STOP, 6, -1);
    DEBUG_SET(DEBUG_AUTOPILOT_STOP, 7, -1);
}

static bool useMicoVio(void)
{
    return posHoldUsesMicoVio() && !FLIGHT_MODE(AUTOPILOT_MODE | GPS_RESCUE_MODE);
}

static void updateMicoVioHold(void)
{
    const bool wasReady = posHold.usingMicoVio && posHold.areSensorsOk;
    posHold.isEnabled = true;
    posHold.usingMicoVio = true;
    posHold.areSensorsOk = predictedVio.estimate.isValidXY && posHoldVioAltitudeReady();
    posHold.isControlOk = false;
    if (posHold.areSensorsOk) {
        const bool reanchor = !wasReady || posHold.referenceEpoch != predictedVio.epoch;
        posHold.referenceEpoch = predictedVio.epoch;
        posHold.isControlOk = positionControlLocal(&predictedVio.estimate, predictedVio.yawDeciDegrees, reanchor, posHoldSticksActive());
    }
    if (!posHold.isControlOk) {
        releaseMicoVioAngles();
    }
}

void posHoldVioModeExited(void)
{
    if (posHold.usingMicoVio) {
        releaseMicoVioAngles();
        setSticksActiveStatus(false);
        posHold.isEnabled = false;
        posHold.isControlOk = false;
        posHold.areSensorsOk = false;
        posHold.usingMicoVio = false;
    }
}
#endif

void updatePosHold(timeUs_t currentTimeUs)
{
#ifdef USE_MICOVIO_POSHOLD
    if (posHoldUsesMicoVio()) {
        if (positionEstimatorGetMicoVio(currentTimeUs, &predictedVio.yawDeciDegrees, &predictedVio.ageMs, &predictedVio.epoch)) {
            // Snapshot the upstream XY estimate at the control tick so Blackbox
            // and positionControlLocal report and use exactly the same state.
            predictedVio.estimate = *positionEstimatorGetEstimate();
            predictedVio.updatedAtUs = currentTimeUs;
        } else {
            predictedVio.estimate.isValidXY = false;
        }
        if (FLIGHT_MODE(POS_HOLD_MODE) && useMicoVio()) {
            updateMicoVioHold();
            return;
        }
    } else {
        predictedVio.estimate.isValidXY = false;
    }
    posHoldVioModeExited();
#else
    UNUSED(currentTimeUs);
#endif
    if (FLIGHT_MODE(POS_HOLD_MODE) || FLIGHT_MODE(GPS_RESCUE_MODE)) {
        if (!posHold.isEnabled) {
            resetPositionControl(POSHOLD_TASK_RATE_HZ);
            posHold.isControlOk = true;
            posHold.isEnabled = true;
        }
    } else {
        if (posHold.isEnabled) {
            setSticksActiveStatus(false);
        }
        posHold.isEnabled = false;
    }

    if (posHold.isEnabled) {
        setSticksActiveStatus(posHoldSticksActive());
        const bool sensorsWereOk = posHold.areSensorsOk;
        posHold.areSensorsOk = sensorsOk();
        if (posHold.areSensorsOk) {
            if (!sensorsWereOk) {
                // Sensors came back after a dropout: the craft drifted while
                // blind, so resuming against the pre-dropout target would
                // lurch toward it — or trip the sanity fence on the spot.
                // Re-anchor the hold at the current position instead.
                positionControlReanchor();
            }
            posHold.isControlOk = positionControl();
        } else {
            clearPositionAngles();
        }
    }
}

bool isAutopilotInControl(void)
{
#ifdef USE_MICOVIO_POSHOLD
    // RX may switch between manual POSHOLD and a mission between XY ticks.
    if (FLIGHT_MODE(POS_HOLD_MODE) && posHold.usingMicoVio != useMicoVio()) {
        return false;
    }
#endif
    return posHold.isEnabled && posHold.isControlOk && posHold.areSensorsOk;
}

bool posHoldFailure(void) {
#ifdef USE_MICOVIO_POSHOLD
    if (useMicoVio() && !FLIGHT_MODE(POS_HOLD_MODE) && IS_RC_MODE_ACTIVE(BOXPOSHOLD)
        && ARMING_FLAG(ARMED) && wasThrottleRaised()) {
        return !posHoldReady();
    }
#endif
    return FLIGHT_MODE(POS_HOLD_MODE) && (!posHold.isControlOk || !posHold.areSensorsOk);
}

// Pre-engagement readiness: the entry conditions alone, without the
// control-failure checks in posHoldFailure() that only apply once engaged.
bool posHoldReady(void) {
#ifdef USE_MICOVIO_POSHOLD
    if (useMicoVio()) {
        const timeUs_t now = micros();
        float yawDeciDegrees;
        int ageMs;
        uint32_t epoch;
        // RX can run between estimator and controller ticks. Verify that the
        // estimator still accepts the reference used by the last control tick.
        return predictedVio.estimate.isValidXY && cmpTimeUs(now, predictedVio.updatedAtUs) <= MICOVIO_IMU_MAX_GAP_US
            && posHoldVioAltitudeReady() && positionEstimatorGetMicoVio(now, &yawDeciDegrees, &ageMs, &epoch)
            && predictedVio.epoch == epoch;
    }
#endif
    return sensorsOk();
}

#endif // USE_POSITION_HOLD

#endif // !USE_WING
