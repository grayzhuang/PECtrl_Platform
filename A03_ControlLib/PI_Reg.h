/* SPDX-License-Identifier: Apache-2.0 */
#ifndef PI_REG_H
#define PI_REG_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 单步离散 PI。Ki_Ts 已包含采样周期。调用方保存积分状态并在下一拍传回。
 * 先计算本拍输出，再更新积分。成功返回 1，参数错误返回 0。
 * 两个输出指针必须有效且互异。无内部状态，可供 C Caller 和多个实例复用。 */
uint16_t PI_Reg_Step(float Err, float Kp, float Ki_Ts, float Lower, float Upper, float Integral,
                     float *Cmd, float *Next_Integral);

#ifdef __cplusplus
}
#endif
#endif
