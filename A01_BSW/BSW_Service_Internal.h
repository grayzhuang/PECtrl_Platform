/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file BSW_Service_Internal.h
 * @brief PWM 计数边界预计算和同拍量化的内部接口。
 */

#ifndef BSW_SERVICE_INTERNAL_H
#define BSW_SERVICE_INTERNAL_H

#include "BSW_Service.h"

/**
 * @brief 根据两桥占空比硬限求可表示的计数闭区间。
 *
 * @param[in]   Bridge  按 ABC、UVW 排列的两桥约束
 * @param[in]   Top     PWM 周期寄存器的计数上限
 * @param[out]  Out     两桥可用的比较计数上下界
 *
 * @retval true   两桥均存在合法计数。
 * @retval false  至少一桥没有可用计数。
 *
 * @pre 指针有效，Top 非零，静态区间已核准。
 * @post 任一桥无解时不发布。周期或占空比硬限改变后须重新求解。
 */
bool PWM_Cmp_Lim_Prepare(const Struct_Bridge Bridge[2], uint16_t Top, Struct_PWM_Lim *Out);

/**
 * @brief 使用已绑定的分桥计数区间量化同拍占空比。
 *
 * @param[in]      Duty  已按桥限幅的六相占空比
 * @param[in,out]  PWM   当前实例的周期、分桥边界和六相比较计数
 *
 * @pre 占空比已经限幅，当前实例已按最终周期建立计数上下界。
 * @post 仅更新比较计数，不改变输出许可。
 */
void PWM_Cmp_Prepared_Step(const Struct_Phs *Duty, Struct_PWM *PWM);

#endif
