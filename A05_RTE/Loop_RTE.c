/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file Loop_RTE.c
 * @brief 单回路采样、控制计算与输出提交的同步调度。
 */

#include "Loop_RTE.h"

/** @brief 以一次板级读取冻结输入，计算完成后统一写回。 */
void Loop_RTE_Step(Struct_Board *Board, Struct_Loop_State *Loop, const Struct_Loop_Cfg *Cfg)
{
    const Struct_Sample Sample = BSP_Read(Board);
    const Struct_Loop_Out Out = Loop_Step(Loop, Cfg, Sample);
    BSP_Write(Board, Out);
}
