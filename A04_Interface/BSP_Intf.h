/* SPDX-License-Identifier: Apache-2.0 */
#ifndef BSP_INTF_H
#define BSP_INTF_H

#include "Loop_IO.h"

/* 板级实现持有上下文，每拍读取一次输入，提交一次输出。 */
typedef struct Struct_Board Struct_Board;
Struct_Sample BSP_Read(Struct_Board *Board);
void BSP_Write(Struct_Board *Board, Struct_Loop_Out Out);

#endif
