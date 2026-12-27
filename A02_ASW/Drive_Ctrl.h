/* SPDX-License-Identifier: Apache-2.0 */
#ifndef DRIVE_CTRL_H
#define DRIVE_CTRL_H

#include "Product_Cfg.h"
#include "Drive_IO.h"
#include "Flt_Diag.h"

typedef struct {
    bool is_Started;
    uint32_t Time;
    float Ang;
    Struct_Fil Spd;
} Struct_Motion_State;
typedef struct { float Ang, Spd, Omega; bool is_Ready; } Struct_Motion;
typedef struct { float Sample[2], Center[2]; } Struct_Phs_Ang;
typedef struct {
    uint16_t Owner;
    uint32_t Sequence;
    bool is_Seen, is_Low_Enb, is_Low_Rst;
    Struct_Drive_Cmd Cmd;
} Struct_Cmd_Edge;
typedef struct {
    uint32_t ID, Start_Time, Exit_Time;
    bool is_Charging, is_Exiting, is_Cancelled;
} Struct_Bootstrap;
typedef struct {
    float Ramp, Integral, Trq, Trq_Ramp;
    uint32_t Evt, Time;
    bool is_Valid, is_Limited;
} Struct_Spd_State;
typedef struct {
    Struct_Cur_Point Point;
    float Trq_Read; /* Trq_Cmd 读到的请求，限幅与斜坡之前，N·m */
    uint32_t Inst, Evt, Origin, Ver;
    bool is_Valid;
} Struct_Cur_Cmd;
typedef struct {
    Struct_Axes Integral;
    bool is_Pre;
} Struct_Cur_Ctrl_State;
/* 只含随运行结束整体归零的状态。速度斜坡在下一次获准的速度拍取反馈。 */
typedef struct {
    Struct_Spd_State Spd;
    Struct_Cur_Ctrl_State Cur;
    bool is_Published;
} Struct_Mtr_Ctrl_State;
/* 单写者发布。实例、电机、配置版与派生版必须同时匹配。 */
typedef struct {
    uint32_t Inst, Ver;
    Enum_Mtr_ID e_Mtr;
    bool is_Valid;
} Struct_Param_Permit;

/* 故障字 b3～b6，按母线及方向保留来源。整机故障类别见 PE_F_UNDER、PE_F_OVER。 */
enum {
    PE_BUS_ABC_UNDER = 1U << 3, PE_BUS_ABC_OVER = 1U << 4,
    PE_BUS_UVW_UNDER = 1U << 5, PE_BUS_UVW_OVER = 1U << 6
};
typedef struct {
    Struct_Flt_Confirm Under, Over;
    uint32_t First_Under_Evt, First_Over_Evt; /* 本轮首次确认的控制事件号 */
} Struct_Bus_Flt;

typedef struct {
    uint32_t Inst, Entered_Time, Flt_Latched, First_Cause, First_Evt;
    Enum_Drive_Mode e_Mode;
    Enum_Cmd_Src e_Src;
    uint16_t Owner, Bad_Phs_Mask, Over_Phs_Mask, Trip_Bridge_Mask;
    Struct_Cmd_Edge Edges;
    Struct_Bootstrap Bootstrap;
    Struct_Motion_State Motion;
    Struct_Flt_Confirm Phs[6];
    Struct_Bus_Flt Bus[2]; /* ABC、UVW 分别计时 */
    uint16_t Bus_Latched; /* 已确认且尚未授权清除的来源位 */
    Struct_Mtr_Ctrl_State Ctrl;
    Struct_Param_Permit Param;
    uint32_t ADC_Ver; /* 原始采集时由产品层在首帧前绑定，工程量入口为零 */
    uint32_t ADC_Sample;
    bool is_ADC_Seen;
} Struct_Drive_State;
typedef struct {
    Struct_Actuation Req;
    Enum_Drive_Mode e_Mode;
    Struct_Cur_Cmd Cmd;
    Struct_Motion Motion;
    Struct_Axes Fbk, Old;
    Struct_Cur_Reg Ctrl;
    Struct_Mod Mod;
    float Spd_Fbk; /* 速度环实调时使用的拍初反馈，r/min */
    uint32_t Flt;
    bool is_Spd_Called, is_Loop_Called, is_Waiting, is_Limited;
} Struct_Drive_Out;

/* 单写者。指针非空，输入、状态与输出区不重叠。时间戳同一微秒时基。
 * 仅在零初始化或已获准的完整重建时调用 Init。正常复位通过 Drive_Ctrl_Step。 */
Enum_Status Drive_Ctrl_Init(Struct_Drive_State *State, uint32_t Inst, const Struct_Drive_Param *Param);
bool Drive_Ctrl_Param_Valid(const Struct_Drive_State *State, const Struct_Drive_Param *Param);
bool Drive_Ctrl_ADC_Matches(const Struct_Drive_State *State, const Struct_Drive_In *In);
Enum_Status Drive_Ctrl_Step(Struct_Drive_State *State, const Struct_Drive_Param *Param,
                            const Struct_Drive_In *In, bool is_Spd_Due, Struct_Drive_Out *Out);
bool Motion_Fbk_Step(Struct_Motion_State *State, const Struct_Drive_Param *Param, float Mech,
                     uint32_t Time, Struct_Motion *Out);
bool Phs_Ang_Step(const Struct_Drive_Param *Param, const Struct_Timing *Timing, Struct_Motion Motion,
                  Struct_Phs_Ang *Out);
bool Spd_Ctrl_Step(Struct_Spd_State *State, const Struct_Drive_Param *Param, const Struct_Drive_In *In,
                   Struct_Range Trq_Lim, float Old_Spd);
bool Trq_Cmd_Step(Struct_Spd_State *State, const Struct_Drive_Param *Param, Struct_Range Trq_Lim,
                  float Req, float *Trq);
bool Cur_Cmd_Step(const Struct_Drive_Param *Param, const Struct_Drive_In *In, Struct_Motion Motion,
                  Struct_Spd_State *Spd_State, Struct_Cur_Cmd *Out);
void Mtr_Ctrl_Step(Struct_Drive_State *State, const Struct_Drive_Param *Param, const Struct_Drive_In *In,
                   bool is_Spd_Due, float Old_Spd, Struct_Drive_Out *Out);

/* 独立反馈诊断。整拍调用 Drive_Ctrl_Step，不重复执行各控制阶段。 */
bool Drive_Ctrl_Fbk_Step(Struct_Drive_State *State, const Struct_Drive_Param *Param,
                         const Struct_Drive_In *In, Struct_Drive_Out *Out);
/* 独立给定使用本拍运动和诊断结果。提交与收尾仅消费同一次计算的结果。 */
void Mtr_Ctrl_Cmd_Step(Struct_Drive_State *State, const Struct_Drive_Param *Param,
                       const Struct_Drive_In *In, Enum_Gate e_Gate, Struct_Drive_Out *Out);
void Cur_Ctrl_Commit(Struct_Cur_Ctrl_State *State, const Struct_Drive_In *In, Enum_Gate e_Gate,
                     Struct_Drive_Out *Out);
void Mtr_Ctrl_Finish(Struct_Drive_State *State, Enum_Gate e_Gate, Struct_Drive_Out *Out);
void Drive_Ctrl_Latch(Struct_Drive_State *State, const Struct_Drive_In *In, Struct_Drive_Out *Out);

#endif
