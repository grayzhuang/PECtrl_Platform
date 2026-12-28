/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file PI_Reg_Internal.h
 * @brief 多轴调节器与单回路 PI 共用的单轴计算接口。
 */

#ifndef PI_REG_INTERNAL_H
#define PI_REG_INTERNAL_H

#include <stdint.h>

/**
 * @brief 计算单轴 PI 的限幅前输出、控制量和下一拍积分。
 *
 * @param[in]   Err            本拍给定与反馈之差
 * @param[in]   Kp             已核准的非负比例增益
 * @param[in]   Ki_Ts          已乘采样周期的非负积分增益
 * @param[in]   Lower          控制量下限
 * @param[in]   Upper          控制量上限
 * @param[in]   Integral       拍初积分，与控制量同单位
 * @param[out]  Cmd            本拍限幅后的控制量
 * @param[out]  Next_Integral  下一拍使用的积分，与控制量同单位
 * @param[out]  Raw_Value      本拍限幅前的 PI 输出
 *
 * @retval 1  已生成控制量、积分候选及限幅前输出。
 * @retval 0  误差或中间结果非有限。
 *
 * @pre 调用方已核准增益、输出边界和拍初积分，三个输出地址有效且互异。
 * @post 成功时写入三个结果，失败时保留原值。
 */
uint16_t PI_Axis_Step(float Err, float Kp, float Ki_Ts, float Lower, float Upper, float Integral,
                      float *Cmd, float *Next_Integral, float *Raw_Value);
#endif
