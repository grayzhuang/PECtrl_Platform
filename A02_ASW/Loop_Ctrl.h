/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file Loop_Ctrl.h
 * @brief 单回路 PI 应用的初始化、使能与故障处理接口。
 */

#ifndef LOOP_CTRL_H
#define LOOP_CTRL_H

#include "Loop_IO.h"

typedef struct {
    float Integral;
    bool is_Flt_Latched;
} Struct_Loop_State;

/**
 * @brief 根据故障锁存、复位和使能状态执行一次单回路 PI。
 *
 * @param[in,out]  Loop    当前回路的积分与故障锁存状态
 * @param[in]      Cfg     单回路离散 PI 增益和输出边界
 * @param[in]      Sample  本拍给定、反馈及使能和保护信号
 *
 * @return 控制命令和模式，停机或故障时命令为零。
 *
 * @pre 每个回路独占一份零初始化状态。
 * @post 禁用或锁存故障时清零积分。健康且禁用时才接受复位。
 */
Struct_Loop_Out Loop_Step(Struct_Loop_State *Loop, const Struct_Loop_Cfg *Cfg, Struct_Sample Sample);

/* 单回路参考适配器，初始化时按值绑定配置。成功调用也可能返回 PE_FAULT。 */
typedef struct {
    Struct_Loop_Cfg Cfg;
    Struct_Loop_State Loop;
    bool is_Init;
} Struct_Loop_Ctrl;

/**
 * @brief 复位单回路实例并校验、保存 PI 配置。
 *
 * @param[out]  State  单回路实例及其绑定配置
 * @param[in]   Cfg    单回路离散 PI 增益和输出边界
 *
 * @retval PE_OK       已保存有效配置。
 * @retval PE_INVALID  缺少状态或配置无效。
 *
 * @post 只要 State 可写就先清空实例，配置失败后须重新初始化。
 */
Enum_Status Loop_Ctrl_Init(Struct_Loop_Ctrl *State, const Struct_Loop_Cfg *Cfg);

/**
 * @brief 使用实例绑定的 PI 配置执行一拍单回路控制。
 *
 * @param[in,out]  State  单回路实例及其绑定配置
 * @param[in]      In     本拍单回路采样快照
 * @param[out]     Out    单回路控制量和模式
 *
 * @retval PE_OK       已完成调用，运行或故障状态见输出模式。
 * @retval PE_INVALID  缺少输入、输出或已初始化的实例。
 *
 * @post 调用无效且 Out 可写时，命令置零、模式置 PE_DISABLED。输出指针为空时不执行控制。
 */
Enum_Status Loop_Ctrl_Step(Struct_Loop_Ctrl *State, const Struct_Sample *In, Struct_Loop_Out *Out);

#endif
