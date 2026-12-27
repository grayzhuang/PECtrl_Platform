/* SPDX-License-Identifier: Apache-2.0 */
#ifndef PI_REG_INTERNAL_H
#define PI_REG_INTERNAL_H

#include <stdint.h>

/* 增益、边界和拍初积分已核准。三个输出互异，全部成功才写。 */
uint16_t PI_Axis_Step(float Err, float Kp, float Ki_Ts, float Lower, float Upper, float Integral,
                      float *Cmd, float *Next_Integral, float *Raw_Value);
#endif
