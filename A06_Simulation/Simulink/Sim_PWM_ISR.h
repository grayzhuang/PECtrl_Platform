/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file Sim_PWM_ISR.h
 * @brief Simulink C Caller 的 PWM 中断适配与跨拍状态传递接口。
 */

#ifndef SIM_PWM_ISR_H
#define SIM_PWM_ISR_H
#include <stdint.h>

/* 单个虚拟 MCU 的完整状态，仅在同一主机进程中回送。 */
#define PE_ISR_STATE 4096
#define PE_ISR_DIAG 77
#define PE_ISR_EVENT 80

/**
 * @brief 由 Simulink C Caller 执行一次离散 PWM 事件。
 *
 * @param[in]   Samples  按回放端口顺序排列的 14 列输入
 * @param[in]   Mtr_ID   电机型号编号，主机支持 1 和 2
 * @param[in]   Opt      8 项 ISR 选项及 4 项 ADC 启动参数
 * @param[in]   Pre      拍初实例字节快照，冷启动时全零
 * @param[out]  Ctrl     按回放端口顺序排列的 19 列控制结果
 * @param[out]  Diag     按诊断端口目录排列的浮点观测量
 * @param[out]  Evt      按事件端口目录排列的整数记录
 * @param[out]  Next     下一拍反馈的实例字节快照
 * @param[out]  is_OK    调用成功为 1，失败为 0
 *
 * @pre Pre 与 Next 使用独立缓冲区，快照只在相同构建的主机实例内传递。
 * @post 失败时清零 Ctrl、Diag 和 Evt，仍写出 Next。调用方应检查 is_OK。
 * @note 每次从 Pre 恢复实例，重复求值不推进拍初状态，每个离散事件只反馈一次 Next。
 */
void Sim_PWM_ISR(const double Samples[14], double Mtr_ID, const double Opt[12],
                 const uint8_t Pre[PE_ISR_STATE], double Ctrl[19], float Diag[PE_ISR_DIAG],
                 uint32_t Evt[PE_ISR_EVENT], uint8_t Next[PE_ISR_STATE], uint16_t *is_OK);
#endif
