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

#include <stdbool.h>
#include <stdint.h>

#include "common/time.h"
#include "io/micovio.h"

#ifdef USE_MICOVIO

typedef enum {
    MICOVIO_EST_WAIT = 0,
    MICOVIO_EST_WARMUP,
    MICOVIO_EST_TRACKING,
    MICOVIO_EST_STALE,
    MICOVIO_EST_IMU_GAP,
    MICOVIO_EST_BAD_OBSERVATION,
} micoVioEstStatus_e;

// Horizontal estimate in MicoVIO local frame (X = local North, Y = local East).
typedef struct {
    micoVioEstStatus_e status;
    uint32_t epoch;
    uint32_t acceptedCount;
    uint32_t trackingLosses;
    uint32_t stepCount;
    uint32_t updateSeq;
    timeUs_t lastAcceptedRxUs;
    float northCm;
    float eastCm;
    float velNorthCms;
    float velEastCms;
    float accelNorthCmss;       // 5 Hz smoothed bias-corrected accel for autopilot A-term
    float accelEastCmss;
    float accelBiasNorthCmss;
    float accelBiasEastCmss;
    float posVarianceCm2;       // Posterior position variance for trustXY
    float yawDeg;               // VIO-aligned heading in [0, 360), CW from local North
    float innovationNorthCm;
    float innovationEastCm;
    float innovationYawDeg;
} micoVioEstimate_t;

// Vertical estimate from delayed 3-state Z-KF fusing laser ToF or ODOMETRY (-z) + FC IMU.
typedef struct {
    bool valid;
    uint32_t epoch;
    uint32_t stepCount;
    timeUs_t pubTimeUs;
    timeUs_t lastAcceptedRxUs;
    float altCm;
    float velCms;
    float accelCmss;
    float accelBiasCmss;
} micoVioVerticalEstimate_t;

void micoVioEstimatorInit(void);
void micoVioEstimatorReset(void);
void micoVioEstimatorImuUnavailable(void);

// High-rate FC IMU feed (boxcar-averaged into 10 ms history bins).
// accelNorth/East/Up are gravity-removed earth-frame linear accelerations in cm/s^2;
// fcYawDeg is FC heading in degrees (CW-positive).
void micoVioEstimatorImu(timeUs_t nowUs, float accelNorthCmss, float accelEastCmss,
                         float fcYawDeg, float accelUpCmss);

#ifndef UNIT_TEST
// Convenience entry point called from TASK_ATTITUDE (800 Hz in Angle/AltHold/PosHold).
void micoVioEstimatorRecordFcImu(timeUs_t nowUs);
#endif

// Cooperative-task observer registered with io/micovio.c for #331 ODOMETRY frames.
void micoVioEstimatorObserve(const micoVioObservation_t *obs);

// Tilt-compensated laser ToF feed from rangefinderProcess() for direct 3-state Z-KF.
void micoVioEstimatorObserveRange(float aglCm, timeUs_t rxTimeUs);

bool micoVioEstimatorIsTracking(timeUs_t nowUs);
const micoVioEstimate_t *micoVioEstimatorGetEstimate(void);

bool micoVioEstimatorRangeValid(timeUs_t nowUs);
const micoVioVerticalEstimate_t *micoVioEstimatorGetRange(void);

bool micoVioEstimatorVerticalValid(timeUs_t nowUs);
const micoVioVerticalEstimate_t *micoVioEstimatorGetVertical(void);

#endif // USE_MICOVIO
