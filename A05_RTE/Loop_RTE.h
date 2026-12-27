/* SPDX-License-Identifier: Apache-2.0 */
#ifndef LOOP_RTE_H
#define LOOP_RTE_H

#include "BSP_Intf.h"
#include "Loop_Ctrl.h"

/* 调用方决定节拍。板级、回路和配置对象在调用期间必须有效。 */
void Loop_RTE_Step(Struct_Board *Board, Struct_Loop_State *Loop, const Struct_Loop_Cfg *Cfg);

#endif
