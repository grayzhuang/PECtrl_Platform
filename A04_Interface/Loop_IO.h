/* SPDX-License-Identifier: Apache-2.0 */
#ifndef LOOP_IO_H
#define LOOP_IO_H

#include <stdbool.h>

/* 包装层调用状态。成功返回时仍须检查业务模式。 */
typedef enum { PE_OK = 0, PE_INVALID, PE_WAIT, PE_DUPLICATE, PE_REJECTED } PeStatus;

typedef struct {
    float kp;
    float ki_ts;
    float lower;
    float upper;
} PeConfig;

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
