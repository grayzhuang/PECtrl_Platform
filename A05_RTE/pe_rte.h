/* SPDX-License-Identifier: Apache-2.0 */
#ifndef PE_RTE_H
#define PE_RTE_H

#include "pe_board.h"
#include "pe_loop.h"

/* 调用方决定节拍。板级、回路和配置对象在调用期间必须有效。 */
void pe_tick(PeBoard *board, PeLoop *loop, const PeConfig *config);

#endif
