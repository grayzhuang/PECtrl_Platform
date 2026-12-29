/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file Loop_RTE.h
 * @brief 单回路采样、控制计算与输出提交的同步调度接口。
 */

#ifndef LOOP_RTE_H
#define LOOP_RTE_H

#include "BSP_Intf.h"
#include "Loop_Ctrl.h"

/**
 * @brief 同步完成一次单回路采样、控制计算和输出交接。
 *
 * @param[in,out]  Board  当前回路对应的板级实例
 * @param[in,out]  Loop   当前回路的积分与故障锁存状态
 * @param[in]      Cfg    单回路离散 PI 增益和输出边界
 *
 * @pre 调用方按配置所用的采样周期调度，保证板级、回路和配置对象在调用期间有效。
 * @post 本拍输入按值读取一次，控制结果在返回前交给 BSP_Write。禁用或故障拍仍提交零命令。
 */
void Loop_RTE_Step(Struct_Board *Board, Struct_Loop_State *Loop, const Struct_Loop_Cfg *Cfg);

#endif
