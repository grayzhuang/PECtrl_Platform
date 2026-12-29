/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file Drive_PC.h
 * @brief PC 整机回放的输入快照与执行窗口构造接口。
 */

#ifndef DRIVE_PC_H
#define DRIVE_PC_H

#include "Drive_RTE.h"

/**
 * @brief 按活动版本、控制周期和本拍母线读数构造 PC 默认快照。
 *
 * PC 激励逐拍提供 ABC、UVW 两路母线电压（V），Dc_Bus_Volt_Valid_Mask 的低两位依次标记有效性。
 *
 * @param[in]  RTE                     当前实例的调度、参数与控制状态
 * @param[in]  Evt                     本拍控制事件号
 * @param[in]  Now                     当前时刻，μs
 * @param[in]  Dc_Bus_Volt_Meas        两桥实测母线电压，V
 * @param[in]  Dc_Bus_Volt_Valid_Mask  两桥电压有效位，低位对应 ABC
 *
 * @return 供调用者继续填入测量值和命令的工程量帧。
 *
 * @note 默认禁用，预填 1.2 N·m 转矩目标，六相有效且位置、自检与零偏均就绪。
 *        调用者应按场景覆盖测量值、有效位和命令。板端原码启动条件另由采集路径建立。
 */
Struct_Drive_In PC_Frame_Build(const Struct_Drive_RTE *RTE, uint32_t Evt, uint32_t Now,
                               const float Dc_Bus_Volt_Meas[2], uint16_t Dc_Bus_Volt_Valid_Mask);

/**
 * @brief 以输入帧的装载号和时钟构造主机执行窗口。
 *
 * @param[in]  In  本拍整机输入快照
 *
 * @return 六个 PWM 通道均可用的窗口。
 */
Struct_Window_State PC_Window_Build(const Struct_Drive_In *In);

#endif
