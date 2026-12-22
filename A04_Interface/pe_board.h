/* SPDX-License-Identifier: Apache-2.0 */
#ifndef PE_BOARD_H
#define PE_BOARD_H

#include "pe_io.h"

/* 板级实现持有上下文，每拍读取一次输入，提交一次输出。 */
typedef struct PeBoard PeBoard;
PeSample pe_board_read(PeBoard *board);
void pe_board_write(PeBoard *board, PeOutput output);

#endif
