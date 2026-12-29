/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file Drive_RTE_Internal.h
 * @brief 产品适配层使用的整拍调度、PWM 初始化与参数重绑定接口。
 */

#ifndef DRIVE_RTE_INTERNAL_H
#define DRIVE_RTE_INTERNAL_H

#include "Drive_RTE.h"
#include "Drive_Ctrl_Internal.h"

/** @brief 以同一快照的索引取得另一侧，限后台独占构建及 ISR 就绪读取。 */
static inline Struct_Drive_Param *Param_Pending_Get(Struct_Drive_RTE *RTE, uint16_t Idx)
{
    return &RTE->Param_Bank.Param[Idx ^ 1U];
}

/**
 * @brief 在最终许可点处理本次运行的在线 PI 请求。
 *
 * @param[in,out] RTE 本实例。就绪候选冻结，只有此出口可提交在线 PI。
 * @param[in]     Out 同拍控制结果，已包含本入口可见的最终故障
 *
 * @pre 仅对正常完成的控制拍调用一次。板端在出口 OST 处理后调用。
 * @post 限幅和未到期保持，退运与故障拒绝，迁移成功后发布新活动版。
 */
void Param_Calib_PI_Apply(Struct_Drive_RTE *RTE, const Struct_Drive_Out *Out);

/**
 * @brief 在已初始化的目标上执行一次整拍调度。
 *
 * @param[in,out]  RTE     当前实例的调度、参数与控制状态
 * @param[in]      In      本拍整机输入快照
 * @param[in]      Window  本拍装载标识、时钟域、通道可用性和入口故障
 * @param[out]     Out     本拍模式、控制结果、执行请求与故障记录
 * @param[in]      e_Path  本地采集、外部快照或独立单元的调用来源
 *
 * @retval PE_OK         本拍控制调用已完成，输出许可另查本拍状态。
 * @retval PE_WAIT       等待首帧条件，或首帧前复位成功后重新等待。
 * @retval PE_DUPLICATE  与上一次准入的事件号相同，未重复执行控制。
 * @retval PE_REJECTED   首帧故障或执行窗口不合格。
 *
 * @pre 调用方已确认实例和各缓冲区有效，路径与采样来源一致。
 * @note 入口返回前快照及窗口只读。重复事件仍可能触发故障撤权。
 * @see Drive_RTE_Step
 */
Enum_Status RTE_Path_Step(Struct_Drive_RTE *RTE, const Struct_Drive_In *In,
                          const Struct_Window_State *Window, Struct_Drive_Out *Out, Enum_Mtr_Path e_Path);

/**
 * @brief 按目标载波计数和端点策略建立调度实例。
 *
 * @param[out]  RTE          当前实例的调度、参数与控制状态
 * @param[in]   Cfg          产品原始配置
 * @param[in]   Inst         非零驱动实例号
 * @param[in]   Now          当前时刻，μs
 * @param[in]   Clk          非零时钟域标识
 * @param[in]   Top          PWM 周期寄存器的计数上限
 * @param[in]   is_Interior  是否排除零计数和周期上限两个端点
 *
 * @retval PE_OK       实例和 PWM 边界已建立。
 * @retval PE_INVALID  实例号、时钟、配置或可用计数区间无效。
 *
 * @pre 初始化期间独占有效的 RTE 存储区，Top 非零。
 * @post 先置软件禁止，再绑定可用比较区间。失败时实例保持未初始化。
 * @note 指定内部计数区间时再排除 0 和 Top 两端，任一桥无可用整数计数即失败。
 */
Enum_Status Drive_RTE_PWM_Init(Struct_Drive_RTE *RTE, const Struct_Drive_Cfg *Cfg, uint32_t Inst,
                               uint32_t Now, uint32_t Clk, uint16_t Top, bool is_Interior);

/**
 * @brief ADC 重配后重建驱动状态，重新等待首帧并复位分频。
 *
 * @param[in,out]  RTE  当前实例的调度、参数与控制状态
 * @param[in]      Now  当前时刻，μs
 *
 * @pre 调用方已完成独占条件检查和 ADC 配置校验，沿用原机型及活动控制参数。
 * @post 重新开始首帧计时，保留首次故障原因及事件号。
 */
void Drive_RTE_Rebind(Struct_Drive_RTE *RTE, uint32_t Now);

#endif
