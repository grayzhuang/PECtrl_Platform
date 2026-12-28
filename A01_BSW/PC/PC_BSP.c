/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file PC_BSP.c
 * @brief 单回路 PC 示例的内存采样与执行器输出。
 */

#include "PC_BSP.h"

/** @brief 按值返回实例内存中的输入，隔离后续样本更新。 */
Struct_Sample BSP_Read(Struct_Board *Board)
{
    return Board->Sample;
}

/** @brief 先在输出副本中处理非运行状态，再整体写入板级实例。 */
void BSP_Write(Struct_Board *Board, Struct_Loop_Out Out)
{
    if (Out.e_Mode != PE_RUNNING) {
        Out.Cmd = 0.0f;
    }
    Board->Out = Out;
}
