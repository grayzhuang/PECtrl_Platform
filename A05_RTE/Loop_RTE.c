/* SPDX-License-Identifier: Apache-2.0 */
#include "Loop_RTE.h"

void Loop_RTE_Step(Struct_Board *Board, Struct_Loop_State *Loop, const Struct_Loop_Cfg *Cfg)
{
    const Struct_Sample Sample = BSP_Read(Board);
    const Struct_Loop_Out Out = Loop_Step(Loop, Cfg, Sample);
    BSP_Write(Board, Out);
}
