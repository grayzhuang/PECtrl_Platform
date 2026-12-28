/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file Loop_IO.h
 * @brief 单回路应用的采样、配置与输出类型。
 */

#ifndef LOOP_IO_H
#define LOOP_IO_H

#include <stdbool.h>

/* 包装层调用状态。成功返回时仍须检查业务模式。 */
typedef enum { PE_OK = 0, PE_INVALID, PE_WAIT, PE_DUPLICATE, PE_REJECTED } Enum_Status;

typedef struct {
    float Kp;
    float Ki_Ts;
    float Lower;
    float Upper;
} Struct_Loop_Cfg;

/* 每拍输入快照。物理单位由产品指定，指令和反馈必须同量纲。 */
typedef struct {
    float Ref;
    float Fbk;
    bool is_Valid;
    bool is_Enb;
    bool is_Trip;
    bool is_Rst;
} Struct_Sample;

typedef enum {
    PE_DISABLED = 0,
    PE_RUNNING,
    PE_FAULT
} Enum_Mode;

typedef struct {
    float Cmd;
    Enum_Mode e_Mode;
} Struct_Loop_Out;

#endif
