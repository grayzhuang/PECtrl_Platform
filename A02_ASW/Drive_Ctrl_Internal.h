/* SPDX-License-Identifier: Apache-2.0 */
#ifndef DRIVE_CTRL_INTERNAL_H
#define DRIVE_CTRL_INTERNAL_H

#include "Drive_Ctrl.h"

#if PE_UNIT_TEST
typedef struct { uint32_t Inst, Evt; bool is_Start, is_Rst; } Struct_UT_Cmd_Edge;
extern Struct_UT_Cmd_Edge UT_Cmd_Edge;
/* 仅在独立测试实例上推进一次反馈诊断。返回恢复资格，Out->Flt 为合并锁存前的本拍故障。 */
bool UT_Drive_Ctrl_Fbk_Step(Struct_Drive_State *State, const Struct_Drive_Param *Param,
                            const Struct_Drive_In *In, Struct_Drive_Out *Out);
#endif

/* 仅限已构建的控制组、非零实例和独占状态区。 */
void Drive_State_Init(Struct_Drive_State *State, uint32_t Inst, const Struct_Drive_Param *Param);
/* ASW 与 RTE 共用。仅在已有故障或锁存时调用，不重建整个实例。 */
void Drive_Flt_Latch(Struct_Drive_State *State, uint32_t Cause, uint32_t Evt, uint32_t Now);

/* 供 RTE 准入或 Drive_Ctrl_Step 完成入口校验后使用。准入后到交付结束禁止改写本拍快照及活动参数。 */
typedef enum {
    PE_PATH_ACTIVE,   /* 本地原码生成的整拍，组和采集来源均已知 */
    PE_PATH_FRAME,    /* 外部快照，含 RTE 整拍 */
    PE_PATH_UNIT      /* 独立电机或给定单元 */
} Enum_Mtr_Path;

Enum_Status Drive_Ctrl_Active_Step(Struct_Drive_State *State, const Struct_Drive_Param *Param,
                                   const Struct_Drive_In *In, bool is_Spd_Due, Struct_Drive_Out *Out,
                                   Enum_Mtr_Path e_Path);
void Mtr_Ctrl_Rst(Struct_Mtr_Ctrl_State *State);
void Mtr_Ctrl_Path_Step(Struct_Drive_State *State, const Struct_Drive_Param *Param,
                        const Struct_Drive_In *In, bool is_Spd_Due, float Old_Spd, bool is_Boot_Run_Entry, Struct_Drive_Out *Out,
                        Enum_Mtr_Path e_Path);

#if PE_INTEGRATION_TEST
/* PC 单线程逐拍读取，先匹配实例、事件，再看各阶段有效位。 */
typedef struct {
    uint32_t Inst, Evt;
    float Theta_Sample, Theta_Center;
    bool is_Sampled, is_Transformed, is_Same_Sample, is_Same_Center;
    Struct_Phs Volt_Phs_Cmd;
} Struct_Cur_Trace;
extern Struct_Cur_Trace IT_Cur;
#endif
#endif
