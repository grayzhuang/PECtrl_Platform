/* SPDX-License-Identifier: Apache-2.0 */
#include "PC_BSP.h"

Struct_Sample BSP_Read(Struct_Board *Board)
{
    return Board->Sample;
}

void BSP_Write(Struct_Board *Board, Struct_Loop_Out Out)
{
    if (Out.e_Mode != PE_RUNNING) {
        Out.Cmd = 0.0f;
    }
    Board->Out = Out;
}
