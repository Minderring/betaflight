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

#ifdef USE_MICOVIO

#define MICOVIO_BAUDRATE            921600
#define MICOVIO_RANGE_TIMEOUT_US    150000U

typedef struct {
    volatile uint32_t rxBytes;      // Bytes delivered by UART ISR (including FIFO drops)
    volatile uint32_t rxOverruns;   // Bytes discarded because the lock-free RX FIFO was full
    uint32_t validFrames;           // CRC-valid MAVLink frames received
    uint32_t distanceFrames;        // MAVLINK_MSG_ID_DISTANCE_SENSOR (#132) accepted
    uint32_t odometryFrames;        // MAVLINK_MSG_ID_ODOMETRY (#331) accepted
    uint32_t frameErrors;           // Invalid CRC or abandoned partial frames
    uint32_t sequenceGaps;          // Forward MAVLink sequence gaps per sender
    bool portOpen;
} micoVioStats_t;

// Latest decoded sensor reports. Local North/East are MicoVIO's fixed local X/Y axes;
// altitudeCm is upwards (-z * 100); yawDegrees is clockwise from local X.
typedef struct {
    timeUs_t distanceRxTimeUs;
    uint32_t distanceTimeMs;
    uint16_t distanceCm;
    uint16_t distanceMinCm;
    uint16_t distanceMaxCm;
    uint8_t distanceQuality;
    uint8_t distanceOrientation;
    bool distanceReceived;

    timeUs_t odometryRxTimeUs;
    uint8_t odometrySystem;
    uint8_t odometryComponent;
    uint64_t odometryTimeUs;
    uint8_t frameId;
    uint8_t childFrameId;
    uint8_t resetCounter;
    int8_t quality;
    float northCm;
    float eastCm;
    float altitudeCm;               // Upwards from local origin (-z * 100)
    float positionVarianceCm2;      // Max horizontal pose_covariance[0,6] in cm^2
    float northVelocityCms;         // Rotated ODOMETRY twist, diagnostic only
    float eastVelocityCms;
    float yawDegrees;               // Clockwise from local X, [-180, 180)
    bool positionValid;
    bool positionVarianceValid;
    bool altitudeValid;
    bool velocityValid;
    bool yawValid;
} micoVioObservation_t;

typedef enum {
    MICOVIO_RANGE_NO_UPDATE = 0,
    MICOVIO_RANGE_VALID,
    MICOVIO_RANGE_INVALID,
    MICOVIO_RANGE_STALE,
} micoVioRangeResult_e;

bool micoVioInit(void);
bool micoVioEnsureInit(void);
bool micoVioIsPortOpen(void);
void micoVioUpdate(timeUs_t nowUs);

// Single-producer byte ingestion (ISR-safe, timestamped with FC microsecond clock)
void micoVioReceiveByte(uint8_t byte, timeUs_t rxTimeUs);

// Single-consumer range readout for rangefinder_micovio.c
micoVioRangeResult_e micoVioReadRange(timeUs_t nowUs, uint16_t *distanceCm, uint16_t *maxRangeCm, timeUs_t *sampleTimeUs);

const micoVioStats_t *micoVioGetStats(void);
const micoVioObservation_t *micoVioGetObservation(void);

// Observer invoked in cooperative task context after each decoded #331 ODOMETRY frame
void micoVioSetOdometryObserver(void (*observer)(const micoVioObservation_t *));

#endif // USE_MICOVIO
