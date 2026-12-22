/* SPDX-License-Identifier: Apache-2.0 */
#ifndef PE_LOOP_H
#define PE_LOOP_H

#include "pe_io.h"

typedef struct {
    float kp;
    float ki_ts;
    float lower;
    float upper;
} PeConfig;

typedef struct {
    float integral;
    bool fault_latched;
} PeLoop;

/* 每个回路独占一个零初始化的 PeLoop。 */
PeOutput pe_loop_step(PeLoop *loop, const PeConfig *config, PeSample sample);

#endif
