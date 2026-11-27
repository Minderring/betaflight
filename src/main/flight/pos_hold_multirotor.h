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

#ifndef USE_WING
#ifdef USE_POSITION_HOLD

#include "common/time.h"

#define POSHOLD_TASK_RATE_HZ 100 // hz

void posHoldInit(void);
#ifdef USE_MICOVIO_POSHOLD
#include "flight/position_estimator.h"
void posHoldVioModeExited(void);
// Upstream XY Kalman state used at the last control tick, in the VIO local frame.
// Age is measured from the latest fused pose (RX minus sensor delay) to that control tick.
bool posHoldGetVioPrediction(positionEstimate3d_t *est, float *yawDeciDegrees, int *ageMs);
#endif
void updatePosHold(timeUs_t currentTimeUs);
bool isAutopilotInControl(void);

bool posHoldFailure(void);
bool posHoldReady(void);

#endif // USE_POSITION_HOLD
#endif // !USE_WING
