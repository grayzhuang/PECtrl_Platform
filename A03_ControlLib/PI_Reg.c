/* SPDX-License-Identifier: Apache-2.0 */
#include "PI_Reg.h"
#include "PI_Reg_Internal.h"
#include <math.h>
#include <stddef.h>

uint16_t PI_Reg_Step(float Err, float Kp, float Ki_Ts, float Lower, float Upper, float Integral,
                     float *Cmd, float *Next_Integral)
{
    if (Cmd == NULL || Next_Integral == NULL || Cmd == Next_Integral) {
        return 0U;
    }
    *Cmd = 0.0f;
    *Next_Integral = 0.0f;
    if (!isfinite(Kp) || !isfinite(Ki_Ts) ||
        !isfinite(Lower) || !isfinite(Upper) || !isfinite(Integral) ||
        Lower >= Upper || Kp < 0.0f || Ki_Ts < 0.0f) {
        return 0U;
    }

    float Raw;
    return PI_Axis_Step(Err, Kp, Ki_Ts, Lower, Upper, Integral, Cmd, Next_Integral, &Raw);
}

uint16_t PI_Axis_Step(float Err, float Kp, float Ki_Ts, float Lower, float Upper, float Integral,
                      float *Cmd, float *Next_Integral, float *Raw_Value)
{
    if (!isfinite(Err)) return 0U;
    const float Raw = Kp * Err + Integral;
    const float Inc = Ki_Ts * Err;
    if (!isfinite(Raw) || !isfinite(Inc)) {
        return 0U;
    }

    /* 只允许积分朝可用输出范围移动，跨越边界时仅积到边界。 */
    float Delta = 0.0f;
    if (Inc > 0.0f && Raw < Upper) {
        const float Room = Upper - Raw;
        Delta = Inc > Room ? Room : Inc;
    } else if (Inc < 0.0f && Raw > Lower) {
        const float Room = Lower - Raw;
        Delta = Inc < Room ? Room : Inc;
    }
    const float Updated = Integral + Delta;
    if (!isfinite(Updated)) {
        return 0U;
    }
    *Raw_Value = Raw;
    *Cmd = Raw < Lower ? Lower : Raw > Upper ? Upper : Raw;
    *Next_Integral = Updated;
    return 1U;
}
