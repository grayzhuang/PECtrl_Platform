/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file Drive_Replay.h
 * @brief 双三相工程量回放的字段转换、逐拍调度与输出映射接口。
 */

#ifndef DRIVE_REPLAY_H
#define DRIVE_REPLAY_H
#include "Drive_PC.h"

/* 回放列采用 C 的零基下标。输入 0～5 为 ABCUVW 电流（A），6 为机械角（rad），
 * 7 为整机转矩（N·m，ISR 速度模式为 r/min），8 为使能，9 为六相有效掩码，
 * 10 为停机改阻值（Ω，零表示无请求），11、12 为 ABC、UVW 母线电压（V），13 为母线有效掩码。
 * 输出 0～5 为六相占空比（工程量用逻辑请求，原码用比较值除以周期计数），6 为普通 PWM 软件许可，
 * 7～10 为四轴反馈（A），11～14 为已提交积分（V），15～18 为故障、活动版本、模式和活动电阻（Ω）。 */
enum { PE_REPLAY_INPUTS = 14, PE_REPLAY_OUTPUTS = 19 };

/**
 * @brief 校验回放行的使能值及电流、母线有效掩码。
 *
 * @param[in]  Samples  按回放端口顺序排列的 14 列输入
 *
 * @return 三个离散字段均为允许的整数时为 true。
 */
bool Replay_Fields_Valid(const double *Samples);

/**
 * @brief 判断调度状态是否允许继续导出回放数据。
 *
 * @param[in]  e_Status  本拍控制调用状态
 *
 * @return 仅 PE_OK、PE_WAIT 或 PE_REJECTED 返回 true。
 */
static inline bool Replay_Status_Valid(Enum_Status e_Status)
{
    return e_Status == PE_OK || e_Status == PE_WAIT || e_Status == PE_REJECTED;
}

/**
 * @brief 将一行回放输入解码为整机快照。
 *
 * @param[in,out]  RTE      当前实例的调度、参数与控制状态
 * @param[in]      Evt      本拍控制事件号
 * @param[in]      Samples  按回放端口顺序排列的 14 列输入
 * @param[out]     Frame    解码后的整机输入快照
 *
 * @retval true   已生成工程量帧。
 * @retval false  离散字段不合法或改阻请求未完成准备。
 *
 * @post 仅成功时写出 Frame。非零改阻请求要求禁用，准备失败可能已修改标定草稿。
 * @note 申请成功仅表示候选就绪，实际采用与否由后续帧准入决定。
 */
bool Replay_In_Read(Struct_Drive_RTE *RTE, uint32_t Evt, const double *Samples, Struct_Drive_In *Frame);

/**
 * @brief 写出六相请求占空比及本拍的公共观测量。
 *
 * @param[in]   RTE     当前实例的调度、参数与控制状态
 * @param[in]   Result  本拍控制器输出
 * @param[out]  Ctrl    按回放端口顺序排列的 19 列控制结果
 */
void Replay_Out_Write(const Struct_Drive_RTE *RTE, const Struct_Drive_Out *Result, double *Ctrl);

/**
 * @brief 保留前六列占空比，写出其余公共观测量。
 *
 * @param[in]      RTE     当前实例的调度、参数与控制状态
 * @param[in]      Result  本拍控制器输出
 * @param[in,out]  Ctrl    按回放端口顺序排列的 19 列控制结果
 *
 * @pre 调用方已按输入模式生成前六列，本函数仅写第 7 至 19 列。
 */
void Sim_Out_Write(const Struct_Drive_RTE *RTE, const Struct_Drive_Out *Result, double *Ctrl);

/**
 * @brief 按事件号执行一次工程量回放。
 *
 * @param[in,out]  RTE      当前实例的调度、参数与控制状态
 * @param[in]      Evt      本拍控制事件号
 * @param[in]      Samples  按回放端口顺序排列的 14 列输入
 * @param[out]     Ctrl     按回放端口顺序排列的 19 列控制结果
 *
 * @retval true   已生成回放行。
 * @retval false  输入解码或调度状态检查失败。
 *
 * @post 等待和拒绝也可产生回放行，运行模式和输出许可见 Ctrl。
 * @see Replay_Status_Valid
 */
bool Drive_Replay_Step(Struct_Drive_RTE *RTE, uint32_t Evt, const double *Samples, double *Ctrl);
#endif
