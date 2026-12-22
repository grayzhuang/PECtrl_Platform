/* SPDX-License-Identifier: Apache-2.0 */
#ifndef PE_IO_H
#define PE_IO_H

#include <stdbool.h>

/* 每拍输入快照。物理单位由产品指定，指令和反馈必须同量纲。 */
typedef struct {
    float reference;
    float feedback;
    bool valid;
    bool enable;
    bool trip;
    bool reset;
} PeSample;

typedef enum {
    PE_DISABLED = 0,
    PE_RUNNING,
    PE_FAULT
} PeMode;

typedef struct {
    float command;
    PeMode mode;
} PeOutput;

#endif
