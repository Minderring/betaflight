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

#include <math.h>
#include <stddef.h>
#include <string.h>

#include "platform.h"

#ifdef USE_MICOVIO

#include "common/maths.h"
#include "flight/micovio_estimator.h"

#ifndef UNIT_TEST
#include "common/axis.h"
#include "common/vector.h"
#include "fc/runtime_config.h"
#include "flight/imu.h"
#include "sensors/acceleration.h"
#include "sensors/sensors.h"
#endif

// Horizontal 3-state [p, v, b_a] delayed-observation Kalman filter parameters.
// Tuned on MicoAir743v2 3.5" 6S + updated MicoVIO firmware (~15 ms lag, 50-65 Hz ODOMETRY).
#define MICOVIO_XY_DELAY_US             15000U
#define MICOVIO_OBSERVATION_TIMEOUT_US  250000U
#define MICOVIO_IMU_PERIOD_US           10000U  // 100 Hz history bin (boxcar averages 800 Hz IMU)
#define MICOVIO_IMU_GAP_US              30000U
#define MICOVIO_HISTORY_LENGTH          40U     // 400 ms spans delay and timeout
#define MICOVIO_POS_VAR_CM2             9.0f    // (3 cm)^2 nominal hover variance
#define MICOVIO_POS_VAR_MAX_CM2         400.0f  // (20 cm)^2 degraded texture cap
#define MICOVIO_NOMINAL_POSE_COV_CM2    16.0f   // Healthy hover pose_covariance[0,6] baseline (~15.3 cm^2)
#define MICOVIO_QUALITY_DEGRADED_THRESH 50      // Inflate R quadratically below quality 50
#define MICOVIO_ACCEL_NOISE_PSD         1600.0f // cm^2/s^3
#define MICOVIO_ACCEL_BIAS_RW_PSD       16.0f   // cm^2/s^5
#define MICOVIO_ACCEL_BIAS_LIMIT_CMSS   100.0f  // +/- 0.1 g horizontal accel bias clamp
#define MICOVIO_INIT_VEL_VAR            2500.0f // (50 cm/s)^2
#define MICOVIO_INIT_BIAS_VAR           400.0f  // (20 cm/s^2)^2
#define MICOVIO_STEP_JUMP_MIN_CM        0.60f   // Absorbs 0.6..1.4 cm keyframe map snaps without velocity impulse
#define MICOVIO_STEP_JUMP_RATE_CMS      25.0f   // Gate relaxation for gaps > 20 ms
#define MICOVIO_STEP_JUMP_MAX_CM        100.0f  // Catastrophic jump rejection
#define MICOVIO_MAX_ACCEL_CMSS          40000.0f
#define MICOVIO_YAW_ALIGNMENT_TAU_S     0.25f
#define MICOVIO_ACCEL_LPF_HZ            5.0f    // Smooths bias-corrected accel for autopilot A-term

// Direct 3-state [z, vz, bz] delayed Z-KF for tilt-compensated laser ToF (primary indoor Z).
// Measured MicoVIO laser ToF lag vs FC IMU is ~45-85 ms (50 ms nominal) with 1 cm LSB
// quantization; observer poles (lp ~ 3.4/s, lv ~ 5.9/s^2, lb ~ 1.0/s^3) match INAV's
// proven AGL surface filter so 1 cm ToF flicker is rejected while IMU tracks motion at 0 ms lag.
#define MICOVIO_TOF_Z_DELAY_US          50000U  // 50 ms laser ToF lag compensated via 800 Hz boxcar IMU
#define MICOVIO_TOF_Z_TIMEOUT_US        100000U // 100 ms: hands over cleanly to ODOM-z bridge on ToF loss
#define MICOVIO_TOF_Z_POS_VAR_CM2       25.0f   // cm^2: rejects 1 cm laser quantization & flicker
#define MICOVIO_TOF_Z_ACCEL_NOISE_PSD   18.0f   // cm^2/s^3
#define MICOVIO_TOF_Z_BIAS_RW_PSD       0.6f    // cm^2/s^5
#define MICOVIO_TOF_Z_BIAS_LIMIT_CMSS   150.0f  // cm/s^2
#define MICOVIO_TOF_Z_INIT_VEL_VAR      400.0f  // (20 cm/s)^2
#define MICOVIO_TOF_Z_INIT_BIAS_VAR     400.0f  // (20 cm/s^2)^2
#define MICOVIO_TOF_Z_STEP_GATE_CM      50.0f   // physical step rejection threshold
#define MICOVIO_TOF_Z_STEP_MAX_REJECTS  10U     // re-anchor position-only after sustained step

// Vertical 3-state [z, vz, bz] delayed Z-KF for ODOMETRY (-z) (world-frame primary Z).
// Measured MicoVIO ODOMETRY(-z) lags FC boxcar IMU (~19 ms with 15 Hz PT2 acc_lpf_hz)
// by ~85-110 ms (100 ms nominal) due to MicoVIO's internal Z smoothing/ToF fusion;
// soft observer poles (R=16, Sa=18, Sb=0.6) keep ~37 deg closed-loop phase margin while
// exploiting sub-mm ODOM-z smoothness and absorbing 8..30 cm relocalization steps cleanly.
#define MICOVIO_Z_DELAY_US              100000U // 100 ms ODOMETRY(-z) lag relative to FC IMU history
#define MICOVIO_Z_POS_VAR_CM2           16.0f   // (4 cm)^2 nominal vertical observation variance
#define MICOVIO_Z_POS_VAR_MAX_CM2       256.0f  // (16 cm)^2 degraded texture cap
#define MICOVIO_Z_ACCEL_NOISE_PSD       18.0f   // cm^2/s^3
#define MICOVIO_Z_BIAS_RW_PSD           0.6f    // cm^2/s^5
#define MICOVIO_Z_BIAS_LIMIT_CMSS       150.0f  // cm/s^2
#define MICOVIO_Z_INIT_VEL_VAR          400.0f  // (20 cm/s)^2
#define MICOVIO_Z_INIT_BIAS_VAR         400.0f  // (20 cm/s^2)^2
#define MICOVIO_Z_STEP_JUMP_CM          8.0f    // Single-frame raw ODOM-z discontinuity threshold (cm)
#define MICOVIO_Z_STEP_JUMP_RATE_CMS    300.0f  // Gate relaxation for packet gaps > 20 ms
#define MICOVIO_Z_RESET_JUMP_CM         30.0f   // Reset Z-KF on >30 cm raw relocalization jump
#define MICOVIO_Z_MAX_INNOVATION_CM     100.0f  // Reset Z-KF if KF state diverges >100 cm from ODOM-z

#define MICOVIO_MAV_FRAME_LOCAL_FRD     20U
#define MICOVIO_MAV_FRAME_BODY_FRD      12U
#define MICOVIO_GRAVITY_CMSS            980.665f

typedef struct {
    timeUs_t time;
    float north;
    float east;
    float up;
    float yaw;
} micoVioImuSample_t;

typedef struct {
    float x;
    float y;
    float vx;
    float vy;
    float bx;
    float by;
} micoVioMotion_t;

typedef struct {
    float z;
    float v;
    float b;
} micoVioVerticalMotion_t;

// Symmetric 3x3 covariance for [p, v, b_a] (shared by X and Y axes).
typedef struct {
    float pp;
    float pv;
    float pb;
    float vv;
    float vb;
    float bb;
} micoVioCov3_t;

static micoVioImuSample_t history[MICOVIO_HISTORY_LENGTH];
static unsigned latest;
static unsigned sampleCount;
static float accNorthSum;
static float accEastSum;
static float accUpSum;
static unsigned accSampleCount;
static timeUs_t lastImuCallUs;

static bool initialized;
static bool warmedUp;
static bool haveSensorClock;
static bool sensorClockStale;
static bool haveRestartCandidate;
static uint64_t lastSensorTime;
static uint64_t restartCandidateTime;
static timeUs_t lastDistinctRx;
static timeUs_t fusedTime;
static timeUs_t firstTime;
static uint8_t lastReset;
static uint8_t sourceSystem;
static uint8_t sourceComponent;
static unsigned warmupSamples;

static float yawOffsetDeg;
static float alignmentSin;
static float alignmentCos;
static float smoothedAccelNorth;
static float smoothedAccelEast;

static micoVioMotion_t posterior;
static micoVioCov3_t covariance;
static micoVioEstimate_t estimate;

static micoVioVerticalMotion_t zPost;
static micoVioCov3_t zCov;
static timeUs_t zFusedTime;
static timeUs_t zLastAcceptedRx;
static bool zInitialized;
static float zFrameOffset;
static float zLastRawAltCm;
static float smoothedOdomAccelUp;
static micoVioVerticalEstimate_t vertical;

static micoVioVerticalMotion_t tofPost;
static micoVioCov3_t tofCov;
static timeUs_t tofFusedTime;
static timeUs_t tofLastAcceptedRx;
static bool tofInitialized;
static uint8_t tofStepRejects;
static float smoothedAccelUp;
static micoVioVerticalEstimate_t tofVertical;

static float wrapSignedDeg(float value)
{
    while (value >= 180.0f) {
        value -= 360.0f;
    }
    while (value < -180.0f) {
        value += 360.0f;
    }
    return value;
}

static float wrapHeading360(float value)
{
    while (value >= 360.0f) {
        value -= 360.0f;
    }
    while (value < 0.0f) {
        value += 360.0f;
    }
    return value;
}

static void invalidate(micoVioEstStatus_e status)
{
    if (estimate.status == MICOVIO_EST_TRACKING) {
        estimate.trackingLosses++;
    }
    initialized = false;
    warmedUp = false;
    warmupSamples = 0;
    smoothedAccelNorth = 0.0f;
    smoothedAccelEast = 0.0f;
    estimate.status = status;
}

static void zReset(void)
{
    zInitialized = false;
    zFrameOffset = 0.0f;
    zLastRawAltCm = 0.0f;
    smoothedOdomAccelUp = 0.0f;
    vertical.valid = false;
}

static void tofReset(void)
{
    tofInitialized = false;
    tofStepRejects = 0;
    smoothedAccelUp = 0.0f;
    tofVertical.valid = false;
}

void micoVioEstimatorReset(void)
{
    sampleCount = 0;
    latest = 0;
    accNorthSum = 0.0f;
    accEastSum = 0.0f;
    accUpSum = 0.0f;
    accSampleCount = 0;
    lastImuCallUs = 0;
    haveSensorClock = false;
    sensorClockStale = false;
    haveRestartCandidate = false;
    lastSensorTime = 0;
    restartCandidateTime = 0;
    lastDistinctRx = 0;
    fusedTime = 0;
    firstTime = 0;
    lastReset = 0;
    sourceSystem = 0;
    sourceComponent = 0;
    yawOffsetDeg = 0.0f;
    alignmentSin = 0.0f;
    alignmentCos = 1.0f;
    smoothedAccelNorth = 0.0f;
    smoothedAccelEast = 0.0f;
    memset(&estimate, 0, sizeof(estimate));
    memset(&vertical, 0, sizeof(vertical));
    memset(&tofVertical, 0, sizeof(tofVertical));
    invalidate(MICOVIO_EST_WAIT);
    zReset();
    tofReset();
}

void micoVioEstimatorInit(void)
{
    micoVioEstimatorReset();
    micoVioSetOdometryObserver(micoVioEstimatorObserve);
}

void micoVioEstimatorImuUnavailable(void)
{
    sampleCount = 0;
    accNorthSum = 0.0f;
    accEastSum = 0.0f;
    accUpSum = 0.0f;
    accSampleCount = 0;
    invalidate(MICOVIO_EST_IMU_GAP);
    zReset();
    tofReset();
}

static bool historyIndex(timeUs_t time, unsigned *index)
{
    if (!sampleCount || cmpTimeUs(time, history[latest].time) > 0) {
        return false;
    }
    unsigned i = latest;
    for (unsigned n = 0; n < sampleCount; n++) {
        if (cmpTimeUs(time, history[i].time) >= 0) {
            *index = i;
            return true;
        }
        i = (i + MICOVIO_HISTORY_LENGTH - 1U) % MICOVIO_HISTORY_LENGTH;
    }
    return false;
}

static float intervalFraction(timeUs_t time, const micoVioImuSample_t *left, const micoVioImuSample_t *right)
{
    const timeDelta_t span = cmpTimeUs(right->time, left->time);
    if (span <= 0) {
        return 0.0f;
    }
    return (float)cmpTimeUs(time, left->time) / (float)span;
}

static float headingAt(timeUs_t time, unsigned i)
{
    const micoVioImuSample_t *left = &history[i];
    if (i == latest) {
        return left->yaw;
    }
    const micoVioImuSample_t *right = &history[(i + 1U) % MICOVIO_HISTORY_LENGTH];
    return wrapSignedDeg(left->yaw + intervalFraction(time, left, right) * wrapSignedDeg(right->yaw - left->yaw));
}

static bool predictXYTo(micoVioMotion_t *s, micoVioCov3_t *p, timeUs_t from, timeUs_t to)
{
    unsigned i;
    if (!historyIndex(from, &i) || cmpTimeUs(to, from) < 0 || cmpTimeUs(to, history[latest].time) > 0) {
        return false;
    }
    while (cmpTimeUs(to, from) > 0) {
        const micoVioImuSample_t *left = &history[i];
        i = (i + 1U) % MICOVIO_HISTORY_LENGTH;
        const micoVioImuSample_t *right = &history[i];
        const timeUs_t end = (cmpTimeUs(to, right->time) < 0) ? to : right->time;
        const float middle = 0.5f * (intervalFraction(from, left, right) + intervalFraction(end, left, right));
        const float n = left->north + middle * (right->north - left->north);
        const float e = left->east + middle * (right->east - left->east);
        const float ax = alignmentCos * n - alignmentSin * e + s->bx;
        const float ay = alignmentSin * n + alignmentCos * e + s->by;
        const float dt = cmpTimeUs(end, from) * 1e-6f;
        const float dt2 = dt * dt;
        const float hdt2 = 0.5f * dt2;

        s->x += dt * s->vx + hdt2 * ax;
        s->y += dt * s->vy + hdt2 * ay;
        s->vx += dt * ax;
        s->vy += dt * ay;

        if (p != NULL) {
            const float a00 = p->pp + dt * p->pv + hdt2 * p->pb;
            const float a01 = p->pv + dt * p->vv + hdt2 * p->vb;
            const float a02 = p->pb + dt * p->vb + hdt2 * p->bb;
            const float a11 = p->vv + dt * p->vb;
            const float a12 = p->vb + dt * p->bb;
            p->pp = a00 + dt * a01 + hdt2 * a02 + MICOVIO_ACCEL_NOISE_PSD * (dt2 * dt * (1.0f / 3.0f));
            p->pv = a01 + dt * a02 + MICOVIO_ACCEL_NOISE_PSD * hdt2;
            p->pb = a02;
            p->vv = a11 + dt * a12 + MICOVIO_ACCEL_NOISE_PSD * dt;
            p->vb = a12 + MICOVIO_ACCEL_BIAS_RW_PSD * hdt2;
            p->bb = p->bb + MICOVIO_ACCEL_BIAS_RW_PSD * dt;
        }
        from = end;
    }
    return true;
}

static bool predictZToWithNoise(micoVioVerticalMotion_t *s, micoVioCov3_t *p,
                                timeUs_t from, timeUs_t to,
                                float accelNoisePsd, float biasRwPsd)
{
    unsigned i;
    if (!historyIndex(from, &i) || cmpTimeUs(to, from) < 0 || cmpTimeUs(to, history[latest].time) > 0) {
        return false;
    }
    while (cmpTimeUs(to, from) > 0) {
        const micoVioImuSample_t *left = &history[i];
        i = (i + 1U) % MICOVIO_HISTORY_LENGTH;
        const micoVioImuSample_t *right = &history[i];
        const timeUs_t end = (cmpTimeUs(to, right->time) < 0) ? to : right->time;
        const float middle = 0.5f * (intervalFraction(from, left, right) + intervalFraction(end, left, right));
        const float a = left->up + middle * (right->up - left->up) + s->b;
        const float dt = cmpTimeUs(end, from) * 1e-6f;
        const float dt2 = dt * dt;
        const float hdt2 = 0.5f * dt2;

        s->z += dt * s->v + hdt2 * a;
        s->v += dt * a;

        if (p != NULL) {
            const float a00 = p->pp + dt * p->pv + hdt2 * p->pb;
            const float a01 = p->pv + dt * p->vv + hdt2 * p->vb;
            const float a02 = p->pb + dt * p->vb + hdt2 * p->bb;
            const float a11 = p->vv + dt * p->vb;
            const float a12 = p->vb + dt * p->bb;
            p->pp = a00 + dt * a01 + hdt2 * a02 + accelNoisePsd * (dt2 * dt * (1.0f / 3.0f));
            p->pv = a01 + dt * a02 + accelNoisePsd * hdt2;
            p->pb = a02;
            p->vv = a11 + dt * a12 + accelNoisePsd * dt;
            p->vb = a12 + biasRwPsd * hdt2;
            p->bb = p->bb + biasRwPsd * dt;
        }
        from = end;
    }
    return true;
}

static bool predictZTo(micoVioVerticalMotion_t *s, micoVioCov3_t *p, timeUs_t from, timeUs_t to)
{
    return predictZToWithNoise(s, p, from, to, MICOVIO_Z_ACCEL_NOISE_PSD, MICOVIO_Z_BIAS_RW_PSD);
}

static void publishRange(bool updateAccelFilter, float dtS)
{
    if (!tofInitialized) {
        return;
    }
    micoVioVerticalMotion_t cur = tofPost;
    if (!predictZToWithNoise(&cur, NULL, tofFusedTime, history[latest].time,
                             MICOVIO_TOF_Z_ACCEL_NOISE_PSD, MICOVIO_TOF_Z_BIAS_RW_PSD)) {
        tofReset();
        return;
    }
    if (!isfinite(cur.z) || !isfinite(cur.v)) {
        tofReset();
        return;
    }
    const float rawAccUp = history[latest].up + tofPost.b;
    if (updateAccelFilter && dtS > 0.0f) {
        const float rc = 1.0f / (2.0f * M_PIf * MICOVIO_ACCEL_LPF_HZ);
        const float alpha = dtS / (rc + dtS);
        smoothedAccelUp += alpha * (rawAccUp - smoothedAccelUp);
    }
    tofVertical.altCm = cur.z;
    tofVertical.velCms = cur.v;
    tofVertical.accelCmss = smoothedAccelUp;
    tofVertical.accelBiasCmss = tofPost.b;
    tofVertical.pubTimeUs = history[latest].time;
    tofVertical.lastAcceptedRxUs = tofLastAcceptedRx;
    tofVertical.valid = true;
}

void micoVioEstimatorObserveRange(float aglCm, timeUs_t rxTimeUs)
{
    if (!isfinite(aglCm) || aglCm < 0.0f || aglCm > 1500.0f || !sampleCount) {
        return;
    }
    const timeUs_t observed = rxTimeUs - MICOVIO_TOF_Z_DELAY_US;
    unsigned i;
    if (!historyIndex(observed, &i)) {
        return;
    }
    if (tofInitialized && cmpTimeUs(rxTimeUs, tofLastAcceptedRx) > (timeDelta_t)MICOVIO_OBSERVATION_TIMEOUT_US) {
        tofReset();
    }
    if (tofInitialized && cmpTimeUs(observed, tofFusedTime) <= 0) {
        return;
    }

    const float obsVar = MICOVIO_TOF_Z_POS_VAR_CM2;

    if (!tofInitialized) {
        tofPost = (micoVioVerticalMotion_t){ aglCm, 0.0f, 0.0f };
        tofCov = (micoVioCov3_t){
            obsVar, 0.0f, 0.0f,
            MICOVIO_TOF_Z_INIT_VEL_VAR, 0.0f, MICOVIO_TOF_Z_INIT_BIAS_VAR
        };
        tofStepRejects = 0;
        tofVertical.epoch++;
        tofInitialized = true;
    } else {
        micoVioVerticalMotion_t s = tofPost;
        micoVioCov3_t p = tofCov;
        if (!predictZToWithNoise(&s, &p, tofFusedTime, observed,
                                 MICOVIO_TOF_Z_ACCEL_NOISE_PSD, MICOVIO_TOF_Z_BIAS_RW_PSD)) {
            tofReset();
            return;
        }
        const float d = aglCm - s.z;
        if (fabsf(d) > MICOVIO_TOF_Z_STEP_GATE_CM) {
            if (++tofStepRejects < MICOVIO_TOF_Z_STEP_MAX_REJECTS) {
                return;
            }
            // Sustained step (e.g. flying over a table): re-anchor position without velocity spike.
            tofStepRejects = 0;
            s.z = aglCm;
            tofCov = p;
            tofPost = s;
            tofVertical.stepCount++;
        } else {
            tofStepRejects = 0;
            const float invS = 1.0f / (p.pp + obsVar);
            const float kp = p.pp * invS;
            const float kv = p.pv * invS;
            const float kb = p.pb * invS;
            s.z += kp * d;
            s.v += kv * d;
            s.b = constrainf(s.b + kb * d, -MICOVIO_TOF_Z_BIAS_LIMIT_CMSS, MICOVIO_TOF_Z_BIAS_LIMIT_CMSS);
            tofCov = (micoVioCov3_t){
                .pp = kp * obsVar,
                .pv = kv * obsVar,
                .pb = kb * obsVar,
                .vv = fmaxf(0.0f, p.vv - kv * p.pv),
                .vb = p.vb - kv * p.pb,
                .bb = fmaxf(0.0f, p.bb - kb * p.pb),
            };
            tofPost = s;
        }
    }
    tofFusedTime = observed;
    tofLastAcceptedRx = rxTimeUs;
    publishRange(false, 0.0f);
}

static float verticalObservationVarianceCm2(const micoVioObservation_t *o)
{
    float scale = 1.0f;
    if (o->quality > 0 && o->quality < MICOVIO_QUALITY_DEGRADED_THRESH) {
        const float qRatio = (float)MICOVIO_QUALITY_DEGRADED_THRESH / (float)o->quality;
        scale = qRatio * qRatio;
    }
    return constrainf(MICOVIO_Z_POS_VAR_CM2 * scale, MICOVIO_Z_POS_VAR_CM2, MICOVIO_Z_POS_VAR_MAX_CM2);
}

static void publishVertical(bool updateAccelFilter, float dtS)
{
    if (!zInitialized) {
        return;
    }
    micoVioVerticalMotion_t cur = zPost;
    if (!predictZTo(&cur, NULL, zFusedTime, history[latest].time)) {
        zReset();
        return;
    }
    if (!isfinite(cur.z) || !isfinite(cur.v)) {
        zReset();
        return;
    }
    const float rawAccUp = history[latest].up + zPost.b;
    if (updateAccelFilter && dtS > 0.0f) {
        const float rc = 1.0f / (2.0f * M_PIf * MICOVIO_ACCEL_LPF_HZ);
        const float alpha = dtS / (rc + dtS);
        smoothedOdomAccelUp += alpha * (rawAccUp - smoothedOdomAccelUp);
    }
    vertical.altCm = cur.z;
    vertical.velCms = cur.v;
    vertical.accelCmss = smoothedOdomAccelUp;
    vertical.accelBiasCmss = zPost.b;
    vertical.pubTimeUs = history[latest].time;
    vertical.lastAcceptedRxUs = zLastAcceptedRx;
    vertical.valid = true;
}

static void observeVertical(const micoVioObservation_t *o, timeUs_t rx)
{
    if (o->frameId != MICOVIO_MAV_FRAME_LOCAL_FRD || o->quality <= 0 || o->quality > 100
        || !o->altitudeValid || !isfinite(o->altitudeCm) || fabsf(o->altitudeCm) > 1e7f) {
        return;
    }
    const timeUs_t observed = rx - MICOVIO_Z_DELAY_US;
    unsigned i;
    if (!historyIndex(observed, &i)) {
        return;
    }
    if (zInitialized && cmpTimeUs(rx, zLastAcceptedRx) > (timeDelta_t)MICOVIO_OBSERVATION_TIMEOUT_US) {
        zReset();
    }
    if (zInitialized && cmpTimeUs(observed, zFusedTime) <= 0) {
        return;
    }

    const float obsVar = verticalObservationVarianceCm2(o);
    if (!zInitialized) {
        zPost = (micoVioVerticalMotion_t){ o->altitudeCm, 0.0f, 0.0f };
        zCov = (micoVioCov3_t){ obsVar, 0.0f, 0.0f, MICOVIO_Z_INIT_VEL_VAR, 0.0f, MICOVIO_Z_INIT_BIAS_VAR };
        zFrameOffset = 0.0f;
        zLastRawAltCm = o->altitudeCm;
        smoothedOdomAccelUp = 0.0f;
        vertical.epoch++;
        zInitialized = true;
    } else {
        micoVioVerticalMotion_t s = zPost;
        micoVioCov3_t p = zCov;
        if (!predictZTo(&s, &p, zFusedTime, observed)) {
            zReset();
            return;
        }
        // Detect non-kinematic VIO map snaps strictly on raw inter-frame discontinuities
        // (not KF innovation), so velocity/bias observability can never be lost during fast stops.
        const float dtS = cmpTimeUs(observed, zFusedTime) * 1e-6f;
        const float rawDeltaCm = o->altitudeCm - zLastRawAltCm;
        const float stepGateCm = MICOVIO_Z_STEP_JUMP_CM
            + MICOVIO_Z_STEP_JUMP_RATE_CMS * fmaxf(0.0f, dtS - 0.02f);
        zLastRawAltCm = o->altitudeCm;

        if (fabsf(rawDeltaCm) > MICOVIO_Z_RESET_JUMP_CM + MICOVIO_Z_STEP_JUMP_RATE_CMS * fmaxf(0.0f, dtS - 0.02f)) {
            zReset();
            return;
        }
        if (fabsf(rawDeltaCm) > stepGateCm) {
            zFrameOffset += rawDeltaCm;
            zCov = p;
            zPost = s;
            vertical.stepCount++;
        } else {
            const float d = (o->altitudeCm - zFrameOffset) - s.z;
            if (fabsf(d) > MICOVIO_Z_MAX_INNOVATION_CM) {
                zReset();
                return;
            }
            const float invS = 1.0f / (p.pp + obsVar);
            const float kp = p.pp * invS;
            const float kv = p.pv * invS;
            const float kb = p.pb * invS;
            s.z += kp * d;
            s.v += kv * d;
            s.b = constrainf(s.b + kb * d, -MICOVIO_Z_BIAS_LIMIT_CMSS, MICOVIO_Z_BIAS_LIMIT_CMSS);
            zCov = (micoVioCov3_t){
                .pp = kp * obsVar,
                .pv = kv * obsVar,
                .pb = kb * obsVar,
                .vv = fmaxf(0.0f, p.vv - kv * p.pv),
                .vb = p.vb - kv * p.pb,
                .bb = fmaxf(0.0f, p.bb - kb * p.pb),
            };
            zPost = s;
        }
    }
    zFusedTime = observed;
    zLastAcceptedRx = rx;
    publishVertical(false, 0.0f);
}

static float observationVarianceCm2(const micoVioObservation_t *o)
{
    float scale = 1.0f;
    if (o->positionVarianceValid && isfinite(o->positionVarianceCm2)) {
        const float covScale = o->positionVarianceCm2 / MICOVIO_NOMINAL_POSE_COV_CM2;
        if (covScale > scale) {
            scale = covScale;
        }
    }
    if (o->quality > 0 && o->quality < MICOVIO_QUALITY_DEGRADED_THRESH) {
        const float qRatio = (float)MICOVIO_QUALITY_DEGRADED_THRESH / (float)o->quality;
        const float qScale = qRatio * qRatio;
        if (qScale > scale) {
            scale = qScale;
        }
    }
    return constrainf(MICOVIO_POS_VAR_CM2 * scale, MICOVIO_POS_VAR_CM2, MICOVIO_POS_VAR_MAX_CM2);
}

static void publishXY(bool updateAccelFilter, float dtS)
{
    micoVioMotion_t current = posterior;
    if (!predictXYTo(&current, NULL, fusedTime, history[latest].time)) {
        invalidate(MICOVIO_EST_IMU_GAP);
        return;
    }
    if (!isfinite(current.x) || !isfinite(current.y) || !isfinite(current.vx) || !isfinite(current.vy)) {
        invalidate(MICOVIO_EST_BAD_OBSERVATION);
        return;
    }

    const micoVioImuSample_t *curImu = &history[latest];
    const float rawAccNorth = alignmentCos * curImu->north - alignmentSin * curImu->east + posterior.bx;
    const float rawAccEast = alignmentSin * curImu->north + alignmentCos * curImu->east + posterior.by;
    if (updateAccelFilter && dtS > 0.0f) {
        const float rc = 1.0f / (2.0f * M_PIf * MICOVIO_ACCEL_LPF_HZ);
        const float alpha = dtS / (rc + dtS);
        smoothedAccelNorth += alpha * (rawAccNorth - smoothedAccelNorth);
        smoothedAccelEast += alpha * (rawAccEast - smoothedAccelEast);
    }

    estimate.northCm = current.x;
    estimate.eastCm = current.y;
    estimate.velNorthCms = current.vx;
    estimate.velEastCms = current.vy;
    estimate.accelNorthCmss = smoothedAccelNorth;
    estimate.accelEastCmss = smoothedAccelEast;
    estimate.accelBiasNorthCmss = posterior.bx;
    estimate.accelBiasEastCmss = posterior.by;
    estimate.posVarianceCm2 = covariance.pp;
    estimate.yawDeg = wrapHeading360(curImu->yaw + yawOffsetDeg);
    estimate.updateSeq++;
}

void micoVioEstimatorImu(timeUs_t nowUs, float accelNorthCmss, float accelEastCmss,
                         float fcYawDeg, float accelUpCmss)
{
    if (!isfinite(accelNorthCmss) || !isfinite(accelEastCmss) || !isfinite(accelUpCmss) || !isfinite(fcYawDeg)
        || fabsf(accelNorthCmss) > MICOVIO_MAX_ACCEL_CMSS || fabsf(accelEastCmss) > MICOVIO_MAX_ACCEL_CMSS
        || fabsf(accelUpCmss) > MICOVIO_MAX_ACCEL_CMSS || fabsf(fcYawDeg) > 360.0f) {
        micoVioEstimatorImuUnavailable();
        return;
    }

    if (haveSensorClock && cmpTimeUs(nowUs, lastDistinctRx) > (timeDelta_t)MICOVIO_OBSERVATION_TIMEOUT_US) {
        sensorClockStale = true;
        if (estimate.status == MICOVIO_EST_BAD_OBSERVATION) {
            invalidate(MICOVIO_EST_STALE);
        }
    }

    if (accSampleCount > 0) {
        const timeDelta_t callDt = cmpTimeUs(nowUs, lastImuCallUs);
        if (callDt < 0 || (uint32_t)callDt > MICOVIO_IMU_GAP_US) {
            micoVioEstimatorImuUnavailable();
        }
    }

    // Boxcar-average high-rate IMU samples across each 10 ms history bin to prevent aliasing.
    accNorthSum += accelNorthCmss;
    accEastSum += accelEastCmss;
    accUpSum += accelUpCmss;
    accSampleCount++;
    lastImuCallUs = nowUs;

    float binDtS = MICOVIO_IMU_PERIOD_US * 1e-6f;
    if (sampleCount > 0) {
        const timeDelta_t dt = cmpTimeUs(nowUs, history[latest].time);
        if (dt >= 0 && (uint32_t)dt < MICOVIO_IMU_PERIOD_US) {
            return;
        }
        if (dt < 0 || (uint32_t)dt > MICOVIO_IMU_GAP_US
            || fabsf(wrapSignedDeg(fcYawDeg - history[latest].yaw)) > 45.0f) {
            micoVioEstimatorImuUnavailable();
            accNorthSum = accelNorthCmss;
            accEastSum = accelEastCmss;
            accUpSum = accelUpCmss;
            accSampleCount = 1;
            lastImuCallUs = nowUs;
        } else {
            binDtS = dt * 1e-6f;
        }
    }

    const float invCount = 1.0f / (float)accSampleCount;
    latest = (latest + 1U) % MICOVIO_HISTORY_LENGTH;
    history[latest] = (micoVioImuSample_t){
        .time = nowUs,
        .north = accNorthSum * invCount,
        .east = accEastSum * invCount,
        .up = accUpSum * invCount,
        .yaw = wrapSignedDeg(fcYawDeg),
    };
    accNorthSum = 0.0f;
    accEastSum = 0.0f;
    accUpSum = 0.0f;
    accSampleCount = 0;
    if (sampleCount < MICOVIO_HISTORY_LENGTH) {
        sampleCount++;
    }

    if (initialized) {
        if (cmpTimeUs(nowUs, estimate.lastAcceptedRxUs) > (timeDelta_t)MICOVIO_OBSERVATION_TIMEOUT_US) {
            invalidate(MICOVIO_EST_STALE);
        } else if (estimate.status != MICOVIO_EST_BAD_OBSERVATION) {
            publishXY(true, binDtS);
        }
    }

    if (zInitialized) {
        if (cmpTimeUs(nowUs, zLastAcceptedRx) > (timeDelta_t)MICOVIO_OBSERVATION_TIMEOUT_US) {
            zReset();
        } else {
            publishVertical(true, binDtS);
        }
    }

    if (tofInitialized) {
        if (cmpTimeUs(nowUs, tofLastAcceptedRx) > (timeDelta_t)MICOVIO_OBSERVATION_TIMEOUT_US) {
            tofReset();
        } else {
            publishRange(true, binDtS);
        }
    }
}

#ifndef UNIT_TEST
void micoVioEstimatorRecordFcImu(timeUs_t nowUs)
{
    if (!sensors(SENSOR_ACC)) {
        return;
    }
    const float accScale = acc.dev.acc_1G_rec;
    const vector3_t accBF = {{
        acc.accADC.x * accScale,
        acc.accADC.y * accScale,
        acc.accADC.z * accScale
    }};
    vector3_t accEF_NWU;
    matrixVectorMul(&accEF_NWU, &rMat, &accBF);

    const float accelNorth = accEF_NWU.v[NWU_N] * MICOVIO_GRAVITY_CMSS;
    const float accelEast = -accEF_NWU.v[NWU_W] * MICOVIO_GRAVITY_CMSS;
    const float accelUp = (accEF_NWU.v[NWU_U] - 1.0f) * MICOVIO_GRAVITY_CMSS;
    const float fcYawDeg = attitude.values.yaw * 0.1f;

    micoVioEstimatorImu(nowUs, accelNorth, accelEast, fcYawDeg, accelUp);
}
#endif

void micoVioEstimatorObserve(const micoVioObservation_t *o)
{
    if (o == NULL) {
        return;
    }

    const timeUs_t rx = o->odometryRxTimeUs;
    const timeUs_t observed = rx - MICOVIO_XY_DELAY_US;
    if (!sampleCount || cmpTimeUs(history[latest].time, rx) > (timeDelta_t)MICOVIO_OBSERVATION_TIMEOUT_US) {
        return;
    }

    const bool validPose = (o->frameId == MICOVIO_MAV_FRAME_LOCAL_FRD)
        && (o->childFrameId == MICOVIO_MAV_FRAME_BODY_FRD)
        && (o->quality > 0 && o->quality <= 100)
        && o->positionValid && o->yawValid
        && isfinite(o->northCm) && isfinite(o->eastCm) && isfinite(o->yawDegrees)
        && fabsf(o->yawDegrees) <= 180.0f
        && fabsf(o->northCm) <= 1e7f && fabsf(o->eastCm) <= 1e7f;

    const bool sameSource = haveSensorClock
        && sourceSystem == o->odometrySystem
        && sourceComponent == o->odometryComponent;

    if (!sameSource && !validPose) {
        if (!haveSensorClock) {
            estimate.status = MICOVIO_EST_BAD_OBSERVATION;
        }
        return;
    }

    if (haveSensorClock) {
        const timeDelta_t gap = cmpTimeUs(rx, lastDistinctRx);
        if (gap < 0 && !sensorClockStale) {
            return;
        }
        const bool expired = sensorClockStale || (uint32_t)gap > MICOVIO_OBSERVATION_TIMEOUT_US;
        if (!sameSource && !expired) {
            return;
        }
        if (sameSource) {
            if (o->odometryTimeUs == lastSensorTime) {
                return;
            }
            if (o->odometryTimeUs < lastSensorTime) {
                const bool advancing = haveRestartCandidate && o->odometryTimeUs > restartCandidateTime;
                haveRestartCandidate = true;
                restartCandidateTime = o->odometryTimeUs;
                if (!expired || !advancing) {
                    return;
                }
            }
        }
        if (!sameSource || expired || o->resetCounter != lastReset) {
            invalidate(MICOVIO_EST_WARMUP);
            zReset();
        }
    }

    sourceSystem = o->odometrySystem;
    sourceComponent = o->odometryComponent;
    haveSensorClock = true;
    sensorClockStale = false;
    haveRestartCandidate = false;
    lastSensorTime = o->odometryTimeUs;
    lastDistinctRx = rx;
    lastReset = o->resetCounter;

    observeVertical(o, rx);

    if (!validPose) {
        invalidate(MICOVIO_EST_BAD_OBSERVATION);
        return;
    }

    unsigned i;
    if (!historyIndex(observed, &i)) {
        invalidate(MICOVIO_EST_IMU_GAP);
        return;
    }

    const float heading = headingAt(observed, i);
    const float obsVarCm2 = observationVarianceCm2(o);

    if (initialized && cmpTimeUs(rx, estimate.lastAcceptedRxUs) > (timeDelta_t)MICOVIO_OBSERVATION_TIMEOUT_US) {
        invalidate(MICOVIO_EST_STALE);
    }

    if (initialized) {
        micoVioMotion_t s = posterior;
        micoVioCov3_t p = covariance;
        if (!predictXYTo(&s, &p, fusedTime, observed)) {
            invalidate(MICOVIO_EST_IMU_GAP);
            return;
        }
        const float dx = o->northCm - s.x;
        const float dy = o->eastCm - s.y;
        const float dyaw = wrapSignedDeg(o->yawDegrees - wrapSignedDeg(heading + yawOffsetDeg));
        estimate.innovationNorthCm = dx;
        estimate.innovationEastCm = dy;
        estimate.innovationYawDeg = dyaw;

        const float distSq = dx * dx + dy * dy;
        if (distSq > MICOVIO_STEP_JUMP_MAX_CM * MICOVIO_STEP_JUMP_MAX_CM || fabsf(dyaw) > 45.0f) {
            if (estimate.status == MICOVIO_EST_TRACKING) {
                estimate.trackingLosses++;
            }
            estimate.status = MICOVIO_EST_BAD_OBSERVATION;
            return;
        }

        const float dt = cmpTimeUs(observed, fusedTime) * 1e-6f;
        const float jumpGate = MICOVIO_STEP_JUMP_MIN_CM + MICOVIO_STEP_JUMP_RATE_CMS * fmaxf(0.0f, dt - 0.02f);
        if (warmedUp && distSq > jumpGate * jumpGate) {
            // Non-kinematic VIO backend map step: absorb offset into position without velocity/bias impulse.
            s.x = o->northCm;
            s.y = o->eastCm;
            covariance = p;
            estimate.stepCount++;
        } else {
            const float invS = 1.0f / (p.pp + obsVarCm2);
            const float kp = p.pp * invS;
            const float kv = p.pv * invS;
            const float kb = p.pb * invS;
            s.x += kp * dx;
            s.y += kp * dy;
            s.vx += kv * dx;
            s.vy += kv * dy;
            s.bx = constrainf(s.bx + kb * dx, -MICOVIO_ACCEL_BIAS_LIMIT_CMSS, MICOVIO_ACCEL_BIAS_LIMIT_CMSS);
            s.by = constrainf(s.by + kb * dy, -MICOVIO_ACCEL_BIAS_LIMIT_CMSS, MICOVIO_ACCEL_BIAS_LIMIT_CMSS);
            covariance = (micoVioCov3_t){
                .pp = kp * obsVarCm2,
                .pv = kv * obsVarCm2,
                .pb = kb * obsVarCm2,
                .vv = fmaxf(0.0f, p.vv - kv * p.pv),
                .vb = p.vb - kv * p.pb,
                .bb = fmaxf(0.0f, p.bb - kb * p.pb),
            };
        }
        posterior = s;
        yawOffsetDeg = wrapSignedDeg(yawOffsetDeg + (dt / (MICOVIO_YAW_ALIGNMENT_TAU_S + dt)) * dyaw);
        if (warmupSamples < 3U) {
            warmupSamples++;
        }
    } else {
        posterior = (micoVioMotion_t){ o->northCm, o->eastCm, 0.0f, 0.0f, 0.0f, 0.0f };
        covariance = (micoVioCov3_t){ obsVarCm2, 0.0f, 0.0f, MICOVIO_INIT_VEL_VAR, 0.0f, MICOVIO_INIT_BIAS_VAR };
        yawOffsetDeg = wrapSignedDeg(o->yawDegrees - heading);
        estimate.innovationNorthCm = 0.0f;
        estimate.innovationEastCm = 0.0f;
        estimate.innovationYawDeg = 0.0f;
        estimate.epoch++;
        firstTime = observed;
        warmupSamples = 1U;
        initialized = true;
    }

    alignmentSin = sinf(DEGREES_TO_RADIANS(yawOffsetDeg));
    alignmentCos = cosf(DEGREES_TO_RADIANS(yawOffsetDeg));
    fusedTime = observed;
    estimate.lastAcceptedRxUs = rx;
    estimate.acceptedCount++;
    if (!warmedUp && warmupSamples >= 3U && cmpTimeUs(observed, firstTime) >= (timeDelta_t)MICOVIO_XY_DELAY_US) {
        warmedUp = true;
    }
    estimate.status = warmedUp ? MICOVIO_EST_TRACKING : MICOVIO_EST_WARMUP;
    publishXY(false, 0.0f);
}

bool micoVioEstimatorIsTracking(timeUs_t nowUs)
{
    return estimate.status == MICOVIO_EST_TRACKING
        && cmpTimeUs(nowUs, estimate.lastAcceptedRxUs) <= (timeDelta_t)MICOVIO_OBSERVATION_TIMEOUT_US;
}

const micoVioEstimate_t *micoVioEstimatorGetEstimate(void)
{
    return &estimate;
}

bool micoVioEstimatorRangeValid(timeUs_t nowUs)
{
    return tofVertical.valid
        && cmpTimeUs(nowUs, tofVertical.lastAcceptedRxUs) <= (timeDelta_t)MICOVIO_TOF_Z_TIMEOUT_US;
}

const micoVioVerticalEstimate_t *micoVioEstimatorGetRange(void)
{
    return &tofVertical;
}

bool micoVioEstimatorVerticalValid(timeUs_t nowUs)
{
    return vertical.valid
        && cmpTimeUs(nowUs, vertical.lastAcceptedRxUs) <= (timeDelta_t)MICOVIO_OBSERVATION_TIMEOUT_US;
}

const micoVioVerticalEstimate_t *micoVioEstimatorGetVertical(void)
{
    return &vertical;
}

#endif // USE_MICOVIO
