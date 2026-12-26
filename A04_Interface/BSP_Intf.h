/* SPDX-License-Identifier: Apache-2.0 */
#ifndef BSP_INTF_H
#define BSP_INTF_H

#include "Loop_IO.h"

/* 板级实现持有上下文，每拍读取一次输入，提交一次输出。 */
typedef struct PeBoard PeBoard;
PeSample pe_board_read(PeBoard *board);
void pe_board_write(PeBoard *board, PeOutput output);

#endif
