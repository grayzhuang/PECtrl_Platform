/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file PI_Reg.h
 * @brief 调用方持有积分状态的单步离散 PI 调节器接口。
 */

#ifndef PI_REG_H
#define PI_REG_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 执行一步带条件积分抗饱和的离散 PI 调节。
 *
 * 本拍输出取决于拍初积分。积分增量只向可用区间推进，跨越边界时截到边界。
 *
 * @param[in]   Err            本拍给定与反馈之差
 * @param[in]   Kp             非负比例增益，单位为控制量单位除以误差单位
 * @param[in]   Ki_Ts          非负积分增益与采样周期的乘积，单位与 Kp 相同
 * @param[in]   Lower          控制量下限
 * @param[in]   Upper          控制量上限
 * @param[in]   Integral       拍初积分，与 Cmd 同单位
 * @param[out]  Cmd            本拍限幅后的控制量
 * @param[out]  Next_Integral  下一拍积分，与 Cmd 同单位
 *
 * @retval 1  已写出本拍控制量和下一拍积分，包括正常限幅。
 * @retval 0  参数、输出地址或数值计算无效。
 *
 * @pre 两个输出地址有效且互异，下限严格小于上限。
 * @post 指针检查失败时不写输出。其余失败路径将两项输出清零。
 * @note 调用方为每个实例保存积分，每个控制周期只提交一次。C Caller 可按值回送积分。
 */
uint16_t PI_Reg_Step(float Err, float Kp, float Ki_Ts, float Lower, float Upper, float Integral,
                     float *Cmd, float *Next_Integral);

#ifdef __cplusplus
}
#endif
#endif
