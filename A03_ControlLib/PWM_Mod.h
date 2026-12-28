/* SPDX-License-Identifier: Apache-2.0 */
#ifndef PWM_MOD_H
#define PWM_MOD_H

#include "DTP_Types.h"
#include <stdint.h>

typedef struct {
    Struct_Phs Duty;
    float Span[2], Scale[2]; /* 分桥跨度 V、无量纲电压比例 */
    uint16_t Span_Lim_Mask; /* 位 0、1 对应 ABC、UVW */
    bool is_Duty_Corrected; /* 至少一相占空比触及区间外并被限幅 */
} Struct_Mod;

/* 两路实测和调制下限均为 V，按 ABC、UVW 排列。
 * 指针非空，输入与输出分离。两桥均成功后才写入 Out。 */
bool PWM_Mod_Step(const Struct_Phs *Volt, const Struct_Bridge Bridge[2], const float Dc_Bus_Volt_Meas[2],
                  float Vdc_Mod_Min, Struct_Mod *Out);

#endif
