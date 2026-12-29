/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file BSP_Intf.h
 * @brief 单回路调度器与板级实现之间的快照读写接口。
 */

#ifndef BSP_INTF_H
#define BSP_INTF_H

#include "Loop_IO.h"

/* 板级实现持有上下文，每拍读取一次输入，提交一次输出。 */
typedef struct Struct_Board Struct_Board;

/**
 * @brief 从当前回路的板级上下文取得本拍输入副本。
 *
 * @param[in]  Board  当前回路对应的板级实例
 *
 * @return 按值复制的采样快照。
 *
 * @pre Board 指向有效实例，调用期间输入快照保持一致。
 */
Struct_Sample BSP_Read(Struct_Board *Board);

/**
 * @brief 保存单回路执行请求，非运行状态将控制量置零。
 *
 * @param[in,out]  Board  当前回路对应的板级实例
 * @param[in]      Out    单回路控制量和模式
 *
 * @pre Board 可写，Out 来自同一回路本次控制调用。
 * @note 写入的是软件命令，接口不提供执行器实际动作的反馈。
 */
void BSP_Write(Struct_Board *Board, Struct_Loop_Out Out);

#endif
