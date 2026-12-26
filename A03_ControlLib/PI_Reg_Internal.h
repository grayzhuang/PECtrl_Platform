/* SPDX-License-Identifier: Apache-2.0 */
#ifndef PI_REG_INTERNAL_H
#define PI_REG_INTERNAL_H

#include <stdint.h>

/* 增益、边界和拍初积分已核准。三个输出互异，全部成功才写。 */
uint16_t PI_Axis_Calc(float error, float kp, float ki_ts, float lower, float upper,
                      float integral, float *command, float *next_integral, float *raw);
#endif
