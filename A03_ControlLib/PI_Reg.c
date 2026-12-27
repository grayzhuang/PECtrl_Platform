/* SPDX-License-Identifier: Apache-2.0 */
#include "PI_Reg.h"
#include "PI_Reg_Internal.h"
#include <math.h>
#include <stddef.h>

uint16_t pe_pi_step(float error, float kp, float ki_ts, float lower, float upper,
                    float integral, float *command, float *next_integral)
{
    if (command == NULL || next_integral == NULL || command == next_integral) {
        return 0U;
    }
    *command = 0.0f;
    *next_integral = 0.0f;
    if (!isfinite(kp) || !isfinite(ki_ts) ||
        !isfinite(lower) || !isfinite(upper) || !isfinite(integral) ||
        lower >= upper || kp < 0.0f || ki_ts < 0.0f) {
        return 0U;
    }

    float raw;
    return PI_Axis_Calc(error, kp, ki_ts, lower, upper, integral, command, next_integral, &raw);
}

uint16_t PI_Axis_Calc(float error, float kp, float ki_ts, float lower, float upper,
                      float integral, float *command, float *next_integral, float *raw_value)
{
    if (!isfinite(error)) return 0U;
    const float raw = kp * error + integral;
    const float increment = ki_ts * error;
    if (!isfinite(raw) || !isfinite(increment)) {
        return 0U;
    }

    /* 只允许积分朝可用输出范围移动，跨越边界时仅积到边界。 */
    float delta = 0.0f;
    if (increment > 0.0f && raw < upper) {
        const float room = upper - raw;
        delta = increment > room ? room : increment;
    } else if (increment < 0.0f && raw > lower) {
        const float room = lower - raw;
        delta = increment < room ? room : increment;
    }
    const float updated = integral + delta;
    if (!isfinite(updated)) {
        return 0U;
    }
    *raw_value = raw;
    *command = raw < lower ? lower : raw > upper ? upper : raw;
    *next_integral = updated;
    return 1U;
}
