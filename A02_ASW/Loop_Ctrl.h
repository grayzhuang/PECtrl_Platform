/* SPDX-License-Identifier: Apache-2.0 */
#ifndef LOOP_CTRL_H
#define LOOP_CTRL_H

#include "Loop_IO.h"

typedef struct {
    float integral;
    bool fault_latched;
} PeLoop;

/* 每个回路独占一个零初始化的 PeLoop。 */
PeOutput pe_loop_step(PeLoop *loop, const PeConfig *config, PeSample sample);

/* 单回路参考适配器，初始化时按值绑定配置。成功调用也可能返回 PE_FAULT。 */
typedef struct {
    PeConfig config;
    PeLoop loop;
    bool initialized;
} PeAsw;
PeStatus pe_asw_init(PeAsw *self, const PeConfig *config);
PeStatus pe_asw_fast_step(PeAsw *self, const PeSample *input, PeOutput *output);

#endif
