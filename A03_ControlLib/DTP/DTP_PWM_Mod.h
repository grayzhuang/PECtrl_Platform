/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file DTP_PWM_Mod.h
 * @brief 双桥独立的三相电压居中、跨度限制与占空比生成接口。
 */

#ifndef DTP_PWM_MOD_H
#define DTP_PWM_MOD_H

#include "DTP_Types.h"
#include <stdint.h>

typedef struct {
    Struct_Phs Duty; /* 居中并修正后的 ABCUVW 逻辑占空比，尚未量化。 */
    float Span[2], Scale[2]; /* ABC、UVW 缩放前的相间最大电压差（V）和缩放系数，未缩放为 1。 */
    uint16_t Span_Lim_Mask; /* 位 0、1 对应 ABC、UVW */
    bool is_Duty_Corrected; /* 至少一相占空比触及区间外并被限幅 */
} Struct_Mod;

/**
 * @brief 分别调制 ABC 和 UVW 两桥的三相电压。
 *
 * 每桥独立居中，跨度超出可用电压时等比例缩放。换算取实测值与正下限的较大者，
 * 不改变实测电压及其保护判据。单相占空比修正与整桥跨度受限分别报告。
 *
 * @param[in]   Volt              按 ABCUVW 排列的六相电压指令，V
 * @param[in]   Bridge            按 ABC、UVW 排列的两桥约束
 * @param[in]   Dc_Bus_Volt_Meas  两桥实测母线电压，V
 * @param[in]   Vdc_Mod_Min       调制换算的母线电压下限，V
 * @param[out]  Out               六相占空比、分桥跨度与限幅标志
 *
 * @retval true   两桥均成功，允许正常的跨度限制和占空比修正。
 * @retval false  指针、输入范围或数值计算无效。
 *
 * @pre 输入与输出分离，两组桥参数与电压按相同顺序排列。
 * @post 两桥均成功才写出。Span_Lim_Mask 标识受限桥，is_Duty_Corrected 标识逐相裁剪。
 */
bool PWM_Mod_Step(const Struct_Phs *Volt, const Struct_Bridge Bridge[2], const float Dc_Bus_Volt_Meas[2],
                  float Vdc_Mod_Min, Struct_Mod *Out);

#endif
