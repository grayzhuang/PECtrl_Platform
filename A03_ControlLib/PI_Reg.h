/* SPDX-License-Identifier: Apache-2.0 */
#ifndef PI_REG_H
#define PI_REG_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 单步离散 PI。ki_ts 已包含采样周期。调用方保存积分状态并在下一拍传回。
 * 先计算本拍输出，再更新积分。成功返回 1，参数错误返回 0。
 * 两个输出指针必须有效且互异。无内部状态，可供 C Caller 和多个实例复用。 */
uint16_t pe_pi_step(float error, float kp, float ki_ts, float lower, float upper,
                    float integral, float *command, float *next_integral);

#ifdef __cplusplus
}
#endif
#endif
