/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file Loop_IO.h
 * @brief 单回路应用的采样、配置与输出类型。
 */

#ifndef LOOP_IO_H
#define LOOP_IO_H

#include <stdbool.h>

/* 包装层调用状态。成功返回时仍须检查业务模式。 */
/* WAIT 等待首帧，DUPLICATE 为同事件重复调用，REJECTED 为调度拒绝，INVALID 为调用条件无效。 */
typedef enum { PE_OK = 0, PE_INVALID, PE_WAIT, PE_DUPLICATE, PE_REJECTED } Enum_Status;

/* 绕组环从电流误差（A）得到电压（V），Buck 环从电压误差（V）得到占空比。 */
typedef struct {
    float Kp;
    float Ki_Ts; /* 已乘采样周期的积分增益，与 Kp 同量纲。 */
    float Lower; /* 命令下限，须小于同单位的 Upper。 */
    float Upper;
} Struct_Loop_Cfg;

/* 每拍输入快照。物理单位由产品指定，指令和反馈必须同量纲。 */
typedef struct {
    float Ref;
    float Fbk;
    bool is_Valid;
    bool is_Enb;
    bool is_Trip;
    bool is_Rst; /* 仅在无当前故障且禁用时才接受复位。 */
} Struct_Sample;

typedef enum {
    PE_DISABLED = 0,
    PE_RUNNING,
    PE_FAULT
} Enum_Mode;

typedef struct {
    float Cmd; /* 运行时为限幅后的命令，禁用或故障时为零。 */
    Enum_Mode e_Mode;
} Struct_Loop_Out;

#endif
