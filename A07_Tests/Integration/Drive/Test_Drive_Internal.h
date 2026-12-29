/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file Test_Drive_Internal.h
 * @brief 整机集成测试共用的激励构造、单步执行和场景入口。
 *
 * @note 无参 int 检查函数以 0 表示通过，非零表示失败。
 */

#ifndef TEST_DRIVE_INTERNAL_H
#define TEST_DRIVE_INTERNAL_H

#include "Drive_PC.h"
#include "Test_Common.h"

/* 仅供整机测试库共享，每个用例自备实例和初态。 */
extern const float Test_Bus[2]; /* ABC、UVW 两路 48 V 公共激励，各用例在自己的帧副本上改变工况。 */

/**
 * @brief 按 100 μs 周期构造两桥 48 V 的测试帧。
 *
 * @param[in]  RTE  当前实例的调度、参数与控制状态
 * @param[in]  k    从零开始的事件序号
 *
 * @return 从第 3 号事件开始请求使能的输入快照。
 */
Struct_Drive_In Test_Frame(const Struct_Drive_RTE *RTE, uint32_t k);

/**
 * @brief 根据测试帧构造执行窗口并调用一次正式调度。
 *
 * @param[in,out]  RTE  当前实例的调度、参数与控制状态
 * @param[in]      In   本拍整机输入快照
 * @param[out]     Out  本拍模式、控制结果、执行请求与故障记录
 *
 * @return 本拍整机调度状态。
 */
Enum_Status Test_Step(Struct_Drive_RTE *RTE, Struct_Drive_In In, Struct_Drive_Out *Out);

/**
 * @brief 检查工程量入口启动至运行首拍的反馈资格与输出。
 *
 * @param[out]  RTE   当前实例的调度、参数与控制状态
 * @param[out]  Out   本拍模式、控制结果、执行请求与故障记录
 * @param[in]   Inst  非零驱动实例号
 *
 * @return 检查通过返回 0，断言失败返回非零值。
 *
 * @post 成功后处于事件 3 结束时的运行态，已取得前拍反馈资格，尚无普通 PWM 请求。
 */
int Test_Startup(Struct_Drive_RTE *RTE, Struct_Drive_Out *Out, uint32_t Inst);

/** @brief 检查机械角连续性、电角换算与速度反馈。 */
int Test_Motion_Feedback(void);

/** @brief 核对速度调节分频、反馈和转矩保持。 */
int Test_Spd(void);

/** @brief 检查连续事件的控制调用轨迹。 */
int Test_Trace(void);

/** @brief 核对采样、预测和装载的时序约束。 */
int Test_Timing(void);

/** @brief 核对新帧、重复帧和异常帧的准入结果。 */
int Test_Admission(void);

/** @brief 验证运行退出时调节状态清零与重启行为。 */
int Test_Reg_Rst(void);

/** @brief 验证整机使能、保持和复位命令的处理。 */
int Test_Drive_Cmd(void);

/** @brief 核对充电期间的门极请求与转运行交接。 */
int Test_Bootstrap(void);

/** @brief 验证两桥过欠压确认、锁存和恢复。 */
int Test_Bus_Protection(void);

/** @brief 检查执行窗口和故障对 PWM 许可的影响。 */
int Test_PWM_Permission(void);

/** @brief 验证电气反馈、调节和调制结果。 */
int Test_Elec(void);

/** @brief 检查实时限矩变化对整机给定的影响。 */
int Test_Dynamic_Lim(void);

/** @brief 验证标定请求、候选构建和生效流程。 */
int Test_Param_Calib(void);

/** @brief 检查候选版本的发布时间和参数一致性。 */
int Test_Publication(void);

/** @brief 检查运行中收紧速度斜率的条件与生效拍。 */
int Test_Rate_Update(void);

/** @brief 检查输入快照、控制结果和状态的交接。 */
int Test_Snapshot(void);

/** @brief 核对首个有效反馈与后续电流调节资格。 */
int Test_Qualification(void);

/** @brief 验证两个驱动实例交错执行时的状态隔离。 */
int Test_Isolation(void);

#endif
