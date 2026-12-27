/* SPDX-License-Identifier: Apache-2.0 */
#ifndef LOOP_CTRL_H
#define LOOP_CTRL_H

#include "Loop_IO.h"

typedef struct {
    float Integral;
    bool is_Flt_Latched;
} Struct_Loop_State;

/* 每个回路独占一个零初始化的 Struct_Loop_State。 */
Struct_Loop_Out Loop_Step(Struct_Loop_State *Loop, const Struct_Loop_Cfg *Cfg, Struct_Sample Sample);

/* 单回路参考适配器，初始化时按值绑定配置。成功调用也可能返回 PE_FAULT。 */
typedef struct {
    Struct_Loop_Cfg Cfg;
    Struct_Loop_State Loop;
    bool is_Init;
} Struct_Loop_Ctrl;
Enum_Status Loop_Ctrl_Init(Struct_Loop_Ctrl *State, const Struct_Loop_Cfg *Cfg);
Enum_Status Loop_Ctrl_Step(Struct_Loop_Ctrl *State, const Struct_Sample *In, Struct_Loop_Out *Out);

#endif
