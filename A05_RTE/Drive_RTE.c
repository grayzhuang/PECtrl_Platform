/* SPDX-License-Identifier: Apache-2.0 */
#include "Drive_RTE_Internal.h"
#include "Drive_Ctrl_Internal.h"
#include "BSW_Service_Internal.h"
#include "DTP_Ctrl_Internal.h"
#include <math.h>
#include <stddef.h>

Enum_Status Drive_RTE_Init(Struct_Drive_RTE *RTE, const Struct_Drive_Cfg *Cfg, uint32_t Inst,
                           uint32_t Now, uint32_t Clk)
{
    if (!RTE) return PE_INVALID;
    return Drive_RTE_PWM_Init(RTE, Cfg, Inst, Now, Clk, 10000U, false);
}

Enum_Status Drive_RTE_PWM_Init(Struct_Drive_RTE *RTE, const Struct_Drive_Cfg *Cfg, uint32_t Inst,
                               uint32_t Now, uint32_t Clk, uint16_t Top, bool is_Interior)
{
    const Struct_Drive_Cfg Local_Cfg = Cfg ? *Cfg : (Struct_Drive_Cfg){.e_Mtr = MTR_NONE};
    static const Struct_Drive_RTE Initial = {.is_Init = false};
    *RTE = Initial;
    RTE->PWM.is_Inhibit_Cmd = true;
    if (!Inst || !Clk || !ASW_Param_Build(&Local_Cfg, 1, &RTE->Active) ||
        !PWM_Cmp_Lim_Prepare(RTE->Active.Cfg.Bridge, Top, &RTE->PWM.Lim)) goto Invalid;
    if (is_Interior) {
        /* 初始化时与驱动允许的计数取交集，快环直接使用本实例的上下界。 */
        Struct_PWM_Lim *Cmp_Lim = &RTE->PWM.Lim;
        for (int j = 0; j < 2; ++j) {
            if (Cmp_Lim->Low[j] == 0) Cmp_Lim->Low[j] = 1;
            if (Cmp_Lim->High[j] == Top) Cmp_Lim->High[j] = Top - 1U;
            if (Cmp_Lim->Low[j] > Cmp_Lim->High[j]) goto Invalid;
        }
    }
    Drive_State_Init(&RTE->Drive, Inst, &RTE->Active);
    RTE->PWM.Top = Top;
    RTE->Param_Calib.Pending = RTE->Active;
    RTE->Start_Time = Now;
    RTE->Clk = Clk;
    RTE->is_Init = true;
    return PE_OK;
Invalid:
    RTE->Drive.Flt_Latched = PE_F_CONFIG;
    return PE_INVALID;
}

void Drive_RTE_Rebind(Struct_Drive_RTE *RTE, uint32_t Now)
{
    const uint32_t Cause = RTE->Drive.First_Cause, Evt = RTE->Drive.First_Evt;
    Drive_State_Init(&RTE->Drive, RTE->Drive.Inst, &RTE->Active);
    RTE->Drive.First_Cause = Cause;
    RTE->Drive.First_Evt = Evt;
    RTE->is_Acquired = RTE->is_Spd_Due = false;
    RTE->Cnt = 0;
    RTE->Start_Time = Now;
}

Enum_Status Mtr_Select(Struct_Drive_RTE *RTE, Enum_Mtr_ID e_Mtr, uint32_t Now, bool is_Disabled,
                       bool is_PWM_Inhibited)
{
    if (!RTE || !RTE->is_Init || !is_Disabled || !is_PWM_Inhibited || RTE->Drive.Flt_Latched ||
        RTE->Param_Calib.e_Status == PE_READY || RTE->Param_Calib.e_Status == PE_QUEUED ||
        RTE->Drive.e_Mode != PE_STANDBY || !RTE->PWM.is_Inhibit_Cmd ||
        RTE->Active.Ver == UINT32_MAX) return PE_REJECTED;
    const Struct_Mtr_Param *Record = Mtr_Param_Find(e_Mtr);
    Struct_Mtr Mtr;
    if (!Mtr_Param_Convert(Record, &Mtr)) return PE_INVALID;
    /* 按原桥峰值和退磁界核对新机系数。失败前不改活动组。 */
    float Trq_Factor_Zero_Dx;
    if (!Trq_Factor_Zero_Dx_Bind(&Mtr, &RTE->Active.Cfg.Cur_Cmd_Cfg, RTE->Active.Base.Cur_Peak_Max,
                                 &Trq_Factor_Zero_Dx)) return PE_INVALID;
    RTE->Active.Mtr = Mtr;
    RTE->Active.Base.Trq_Factor_Zero_Dx = Trq_Factor_Zero_Dx;
    RTE->Active.Cfg.e_Mtr = e_Mtr;
    RTE->Active.Wdg_Shift = Record->Wdg_Shift;
    ++RTE->Active.Ver;
    RTE->Active.Derived_Ver = RTE->Active.Ver;
    static const Struct_Param_Calib_State Empty = {0};
    RTE->Param_Calib = Empty;
    RTE->Param_Calib.Pending = RTE->Active;
    Drive_RTE_Rebind(RTE, Now);
    return PE_OK;
}

Enum_Param_Calib_Status Param_Calib_Req(Struct_Drive_RTE *RTE, Struct_Param_Calib Param_Calib)
{
    if (!RTE || !RTE->is_Init || !Param_Calib.is_Authorized || !Param_Calib.ID || Param_Calib.Inst != RTE->Drive.Inst)
        return PE_DENIED;
    Struct_Param_Calib_State *Param_Calib_State = &RTE->Param_Calib;
    if (Param_Calib.ID == Param_Calib_State->ID)
        return Param_Calib.Base == Param_Calib_State->Base &&
               Param_Calib.e_Action == Param_Calib_State->Req.e_Action ? Param_Calib_State->e_Status : PE_DENIED;
    if (Param_Calib_State->e_Status == PE_QUEUED ||
        Param_Calib_State->e_Status == PE_READY || Param_Calib.ID < Param_Calib_State->ID ||
        Param_Calib.Base != RTE->Active.Ver)
        return PE_DENIED;
    if (Param_Calib.e_Action == PE_APPLY && (RTE->Drive.e_Mode != PE_STANDBY || RTE->Drive.Flt_Latched ||
                                 !RTE->PWM.is_Inhibit_Cmd)) return PE_DENIED;
    Param_Calib_State->ID = Param_Calib.ID;
    Param_Calib_State->Base = Param_Calib.Base;
    Param_Calib_State->Req = Param_Calib;
    Param_Calib_State->e_Status = PE_QUEUED;
    return PE_QUEUED;
}

static bool Spd_Rate_Only(const Struct_Param_Calib *Param_Calib)
{
    if (Param_Calib->Rs != 0) return false;
    for (unsigned i = 0; i < PE_AXES; ++i) if (Param_Calib->Kp.X[i] != 0) return false;
    return true;
}

/* 仅后台写未占用区。QUEUED 期间 ISR 继续读旧版，不能换机或覆盖请求。 */
Enum_Param_Calib_Status Param_Calib_Idle_Step(Struct_Drive_RTE *RTE)
{
    Struct_Param_Calib_State *Param_Calib_State = &RTE->Param_Calib;
    const Struct_Param_Calib *Param_Calib = &Param_Calib_State->Req;
    const Struct_Drive_Param *Active = &RTE->Active;
    Enum_Param_Calib_Status e_Result = PE_DENIED;
    /* QUEUED 独占请求槽。直到采用或终态，活动基准和请求内容均冻结。 */
    switch (Param_Calib->e_Action) {
    case PE_SAVE:
        e_Result = PE_UNSUPPORTED;
        break;
    case PE_DISCARD:
        Param_Calib_State->Pending = *Active;
        e_Result = PE_IDLE;
        break;
    case PE_DEFAULTS:
    case PE_EDIT: {
        Param_Calib_State->Pending.Derived_Ver = 0;
        if (Param_Calib->e_Action == PE_EDIT) {
            if (!isfinite(Param_Calib->Rs) || Param_Calib->Rs <= 0) break;
            for (unsigned i = 0; i < PE_AXES; ++i)
                if (!isfinite(Param_Calib->Kp.X[i]) || Param_Calib->Kp.X[i] < 0) goto finish;
            Param_Calib_State->Pending = *Active;
            Param_Calib_State->Pending.Mtr.Rs = Param_Calib->Rs;
            Param_Calib_State->Pending.Cfg.Kp = Param_Calib->Kp;
        } else {
            Param_Calib_State->Pending = *Active;
            Param_Calib_State->Pending.Mtr.Rs = Mtr_Param_Find(Active->Cfg.e_Mtr)->Rs;
            Param_Calib_State->Pending.Cfg.Kp = Product_Cfg_Default().Kp;
        }
        Param_Calib_State->Pending.Gain.Kp = Param_Calib_State->Pending.Cfg.Kp;
        e_Result = PE_IDLE;
        break;
    }
    case PE_APPLY:
        if (Param_Calib->Base == UINT32_MAX || RTE->Drive.Flt_Latched || RTE->Drive.e_Mode != PE_STANDBY ||
            !RTE->PWM.is_Inhibit_Cmd || Param_Calib_State->Pending.Ver != Param_Calib->Base ||
            Param_Calib_State->Pending.Derived_Ver != Param_Calib->Base) break;
        /* 草稿中的电阻与四轴比例增益已完成校验和派生。 */
        Param_Calib_State->Pending.Ver = Param_Calib_State->Pending.Derived_Ver = Param_Calib->Base + 1U;
        e_Result = PE_READY;
        break;
    case PE_SPEED_RATE: {
        if (Param_Calib->Base == UINT32_MAX || RTE->Drive.Flt_Latched || RTE->Drive.e_Mode != PE_RUN ||
            RTE->Drive.e_Src != PE_SPEED || !Spd_Rate_Only(Param_Calib) ||
            !(Param_Calib->Spd_Rate > 0 && Param_Calib->Spd_Rate <= Active->Cfg.Spd_Rate)) break;
        /* 旧斜率的步长已有限，收紧只可能下溢。 */
        const float Inc = Param_Calib->Spd_Rate*Active->Spd_Ts;
        if (Inc == 0) break;
        Param_Calib_State->Pending = *Active;
        Param_Calib_State->Pending.Cfg.Spd_Rate = Param_Calib->Spd_Rate;
        Param_Calib_State->Pending.Spd_Inc = Inc;
        Param_Calib_State->Pending.Ver = Param_Calib_State->Pending.Derived_Ver = Param_Calib->Base + 1U;
        e_Result = PE_READY;
        break;
    }
    default:
        break;
    }
finish:
    Param_Calib_State->e_Status = e_Result;
    return e_Result;
}

Enum_Param_Calib_Status Param_Calib_Step(Struct_Drive_RTE *RTE, Struct_Param_Calib Param_Calib)
{
    const Enum_Param_Calib_Status e_Result = Param_Calib_Req(RTE, Param_Calib);
    return e_Result == PE_QUEUED ? Param_Calib_Idle_Step(RTE) : e_Result;
}

static bool Fbk_Frame_Valid(const Struct_Drive_State *State, const Struct_Drive_In *In)
{
    const Struct_ADC_Quality *ADC_Quality = &In->ADC;
    if (!Drive_Ctrl_ADC_Matches(State, In) || (State->ADC_Ver &&
        (ADC_Quality->Reason || ADC_Quality->Received_Mask != 0xffU || ADC_Quality->Sat_Mask || ADC_Quality->Low_Mask || ADC_Quality->High_Mask ||
         ADC_Quality->Failed_Mask || ADC_Quality->Bus_Failed_Mask || ADC_Quality->Bus_Sat_Mask))) return false;
    if (!In->is_Pos_Valid || In->Cur_Phs_Valid_Mask != 63 || In->Dc_Bus_Volt_Valid_Mask != 3 ||
        !(In->Theta_Mech >= 0 && In->Theta_Mech < PE_TAU_F) ||
        !isfinite(In->Dc_Bus_Volt_Meas[0]) || !isfinite(In->Dc_Bus_Volt_Meas[1])) return false;
    for (int i = 0; i < 6; ++i)
        if (In->Identity[i] != i || !isfinite(In->Cur_Phs_Meas.X[i])) return false;
    return true;
}

void Drive_RTE_Inhibit(Struct_Drive_RTE *RTE, Struct_Drive_Out *Out, uint32_t Cause, uint32_t Evt)
{
    if (!RTE || !Out) return;
    RTE->PWM.is_Inhibit_Cmd = true;
    RTE->Drive.Drive_Cmd_Edge.is_Low_Rst = false;
    /* 撤权接口只有事件号，沿用原时标。入口早退和出口跳闸都在本次返回前复位。 */
    Drive_Flt_Latch(&RTE->Drive, Cause, Evt, RTE->Drive.Entered_Time);
    Out->Flt |= RTE->Drive.Flt_Latched;
    Out->e_Mode = PE_FAILURE;
    Out->is_Waiting = false;
}

static void Param_Calib_Apply(Struct_Drive_RTE *RTE, const Struct_Drive_In *In, uint32_t Flt, uint32_t *Ver,
                              bool is_Board)
{
    Struct_Param_Calib_State *Param_Calib_State = &RTE->Param_Calib;
    const Struct_Drive_Cfg *Cfg = &RTE->Active.Cfg;
    const Struct_Drive_Cmd *Drive_Cmd = &In->Drive_Cmd;
    const Struct_Common_Flt_Cfg *Flt_Cfg = &Param_Calib_State->Pending.Cfg.Common_Flt;
    const bool is_Online = Param_Calib_State->Req.e_Action == PE_SPEED_RATE;
    /* READY 只由停机采用和在线斜率发布。服务及入口跳闸已在 faults 中。 */
    if (Flt || RTE->Drive.Flt_Latched || !Drive_Cmd->is_Valid || !Drive_Cmd->Owner ||
        (!is_Board && In->Now - Drive_Cmd->Time >= Cfg->Cmd_Time)) goto denied;
    if (is_Online) {
        if (RTE->Drive.e_Mode != PE_RUN || RTE->Drive.e_Src != PE_SPEED || Drive_Cmd->e_Src != PE_SPEED ||
            Drive_Cmd->Owner != RTE->Drive.Owner || !Drive_Cmd->is_Enb || Drive_Cmd->is_Rst ||
            (!is_Board && (!isfinite(Drive_Cmd->Target) || !In_Range(0, Drive_Cmd->Trq_Lim)))) goto denied;
    } else if (RTE->Drive.e_Mode != PE_STANDBY || !In->is_PWM_Inhibited || Drive_Cmd->is_Enb) goto denied;
    if (RTE->is_Acquired && !Fbk_Frame_Valid(&RTE->Drive, In)) goto denied;
    for (int i = 0; i < 6; ++i)
        if (fabsf(In->Cur_Phs_Meas.X[i]) >= Cfg->Release) goto denied;
    /* 只核对候选版的采用条件，不推进活动版的母线保护计时。 */
    for (int j = 0; j < 2; ++j)
        if (In->Dc_Bus_Volt_Meas[j] <= Flt_Cfg->Dc_Bus_Under_Volt ||
            In->Dc_Bus_Volt_Meas[j] >= Flt_Cfg->Dc_Bus_Over_Volt) goto denied;
    /* 只在速度任务本来就要执行时采用新斜率。沿用拍初斜坡和积分，不补调。 */
    if (is_Online && RTE->Cnt != Cfg->Spd_Phase) return;
    RTE->Active = Param_Calib_State->Pending;
    RTE->Drive.Param.Ver = RTE->Active.Ver;
    *Ver = RTE->Active.Ver;
    Param_Calib_State->Applied_Evt = In->Evt;
    Param_Calib_State->e_Status = PE_APPLIED;
    return;
denied:
    Param_Calib_State->e_Status = PE_DENIED;
}

/* 准入只产生两项可能覆盖原帧的值。保留来帧的错误版本，不能用活动版本掩盖它。 */
typedef struct {
    uint32_t Ver;
    bool is_Rst_Authorized;
} Struct_Frame_Stamp;

static const Struct_Drive_Out Empty_Out = {0};

static Enum_Status Frame_Admission_Step(Struct_Drive_RTE *RTE, const Struct_Drive_In *In,
                                        const Struct_Window_State *Window, Struct_Drive_Out *Out,
                                        Struct_Frame_Stamp *Stamp, Enum_Mtr_Path e_Path)
{
    const Struct_Drive_Cfg *Cfg = &RTE->Active.Cfg;
    uint32_t Flt = In->Trip_Bridge_Mask ? PE_F_TRIP : 0;
    const bool is_Board = e_Path == PE_PATH_ACTIVE && In->e_Cmd_Input != PE_INPUT_OTHER;
    if (is_Board && In->e_Cmd_Input == PE_INPUT_CAN && In->is_Heartbeat_Lost && !Cfg->Common_Flt.is_F16_Masked)
        Flt |= PE_F_LINK;
    if (e_Path == PE_PATH_FRAME) {
        if (In->Inst != RTE->Drive.Inst || In->Ver != RTE->Active.Ver)
            Flt |= PE_F_FRAME;
        if (!In->is_Service_Released) Flt |= PE_F_SERVICE;
    }
    const bool is_Duplicate = RTE->is_Acquired && In->Evt == RTE->Evt;
    const bool is_Local_Late = e_Path == PE_PATH_ACTIVE && Cfg->PWM_Period > Cfg->Pred_Time;
    if (e_Path == PE_PATH_ACTIVE && RTE->is_Acquired && !is_Duplicate && !is_Local_Late) {
        /* 本地续拍必进 ASW。先撤销请求，未执行阶段的观测由该阶段清零。 */
        Out->Gate_Req = Empty_Out.Gate_Req;
        Out->Cur_Cmd.is_Valid = false;
        Out->Spd_Fbk = 0;
        Out->is_Spd_Ctrl_Called = Out->is_Cur_Ctrl_Called = Out->is_Waiting = Out->is_Ctrl_Limited = false;
    } else {
        *Out = Empty_Out;
    }
    /* 只把本拍输入的故障交给 ASW，外部窗口原因仍按原顺序锁存。 */
    Out->Flt = Flt;
    Flt |= Window->Flt;
    if (is_Duplicate) {
        if (Flt) {
            if (RTE->Param_Calib.e_Status == PE_READY) RTE->Param_Calib.e_Status = PE_DENIED;
            Drive_RTE_Inhibit(RTE, Out, Flt, In->Evt);
        }
        return PE_DUPLICATE;
    }
    RTE->PWM.is_Inhibit_Cmd = true;
    if (!RTE->is_Acquired) {
        const bool is_Done = e_Path == PE_PATH_ACTIVE ?
            In->Dc_Bus_Volt_Valid_Mask == 3 && In->is_Pos_Valid &&
            !In->ADC.Failed_Mask && !In->ADC.Sat_Mask &&
            !In->ADC.Low_Mask && !In->ADC.High_Mask :
            In->is_Present && In->Now - In->Time.Pos_Time < Cfg->PWM_Period &&
            In->Now - In->Time.Sample_Time[0] < Cfg->PWM_Period &&
            In->Now - In->Time.Sample_Time[1] < Cfg->PWM_Period && Fbk_Frame_Valid(&RTE->Drive, In);
        /* 首帧前尚无 ASW 调用。故障后只接受另一次禁用、健康且授权的新复位沿。 */
        if (RTE->Drive.Flt_Latched) {
            Struct_Drive_Cmd_Edge *Edge = &RTE->Drive.Drive_Cmd_Edge;
            const Struct_Drive_Cmd *Drive_Cmd = &In->Drive_Cmd;
            const bool is_OK = !Flt && !(RTE->Drive.Flt_Latched & (PE_F_CONFIG | PE_F_SERVICE)) &&
                In->is_PWM_Inhibited && is_Done && Drive_Cmd->is_Valid && Drive_Cmd->Owner && !Drive_Cmd->is_Enb &&
                (is_Board ? !(In->is_Heartbeat_Lost && (RTE->Drive.Flt_Latched & PE_F_LINK)) :
                 In->Now - Drive_Cmd->Time < Cfg->Cmd_Time);
            const bool is_New = is_Board ? In->is_Drive_Cmd_New :
                Drive_Cmd->Sequence != Edge->Sequence && Drive_Cmd->Sequence - Edge->Sequence <= UINT32_MAX/2U;
            if (is_OK && Drive_Cmd->is_Rst && In->is_Rst_Authorized && Edge->is_Low_Rst &&
                Edge->Owner == Drive_Cmd->Owner && is_New) {
                RTE->Drive.Flt_Latched = 0;
                RTE->Drive.e_Mode = PE_SLEEP;
                *Edge = (Struct_Drive_Cmd_Edge){0};
                RTE->Start_Time = In->Now;
                Out->e_Mode = PE_SLEEP;
                Out->is_Waiting = true;
                return PE_WAIT;
            }
            const bool is_Low = is_OK && !Drive_Cmd->is_Rst &&
                (!is_Board || is_New || (Edge->Owner == Drive_Cmd->Owner && Edge->is_Low_Rst));
            Drive_RTE_Inhibit(RTE, Out, Flt, In->Evt);
            Edge->is_Low_Rst = is_Low;
            Edge->Owner = Drive_Cmd->Owner;
            Edge->Sequence = Drive_Cmd->Sequence;
            return PE_REJECTED;
        }
        if (Flt_Timeout(In->Now, RTE->Start_Time, Cfg->Timeout)) Flt |= PE_F_FRAME;
        if (Flt) {
            Drive_RTE_Inhibit(RTE, Out, Flt, In->Evt);
            return PE_REJECTED;
        }
        if (!is_Done || !In->is_PWM_Inhibited) {
            Out->e_Mode = PE_SLEEP;
            Out->is_Waiting = true;
            return PE_WAIT;
        }
    } else {
        if (!In->is_Present) Flt |= PE_F_FRAME;
        if (e_Path == PE_PATH_FRAME) {
            /* 只有外帧携带独立采样号。本地原码取数成功后才自增，不能据此识别漏采。 */
            if (In->Sample != RTE->Sample + 1U) Flt |= PE_F_FRAME;
            for (int j = 0; j < 2; ++j)
                if (In->Now - In->Time.Sample_Time[j] >= Cfg->PWM_Period) Flt |= PE_F_FRAME;
            if (In->Now - In->Time.Pos_Time >= Cfg->PWM_Period) Flt |= PE_F_MOTION;
        }
    }
    if (e_Path == PE_PATH_ACTIVE ? is_Local_Late :
        (In->Time.Clk != RTE->Clk || Window->Clk != RTE->Clk || In->Time.Load_ID != Window->Load_ID ||
         In->Time.Load_Time == In->Now || In->Time.Load_Time - In->Now > Cfg->Pred_Time)) {
        if (Flt) Drive_RTE_Inhibit(RTE, Out, Flt, In->Evt);
        return PE_REJECTED;
    }
    RTE->Sample = In->Sample;
    RTE->Evt = In->Evt;
    Stamp->Ver = In->Ver;
    if (RTE->Param_Calib.e_Status == PE_READY) Param_Calib_Apply(RTE, In, Flt, &Stamp->Ver, is_Board);
    RTE->is_Acquired = true;
    Stamp->is_Rst_Authorized = !Flt && In->is_Rst_Authorized;
    RTE->Drive.Flt_Latched |= Flt;
    RTE->is_Spd_Due = RTE->Cnt == Cfg->Spd_Phase;
    RTE->Cnt = RTE->Cnt + 1U == Cfg->Spd_Div ? 0 : (uint16_t)(RTE->Cnt + 1U);
    ++RTE->Calls;
    return PE_OK;
}

static void Frame_Prepare(Struct_Drive_In *Prepared, const Struct_Drive_In *In,
                          const Struct_Frame_Stamp *Stamp)
{
    *Prepared = *In;
    Prepared->Ver = Stamp->Ver;
    Prepared->is_Rst_Authorized = Stamp->is_Rst_Authorized;
}

Enum_Status Drive_RTE_Begin(Struct_Drive_RTE *RTE, const Struct_Drive_In *In,
                            const Struct_Window_State *Window, Struct_Drive_Out *Out,
                            Struct_Drive_In *Prepared)
{
    Struct_Frame_Stamp Stamp;
    if (!RTE || !RTE->is_Init || !In || !Window || !Out || !Prepared) {
        if (Out) *Out = Empty_Out;
        if (RTE && RTE->is_Init) RTE->PWM.is_Inhibit_Cmd = true;
        return PE_INVALID;
    }
    const Enum_Status e_Ready = Frame_Admission_Step(RTE, In, Window, Out, &Stamp, PE_PATH_FRAME);
    if (e_Ready == PE_OK) {
        Out->Flt = 0;
        Frame_Prepare(Prepared, In, &Stamp);
    }
    return e_Ready;
}

Enum_Status Drive_RTE_Finish(Struct_Drive_RTE *RTE, const Struct_Drive_In *Prepared,
                             const Struct_Window_State *Window, Struct_Drive_Out *Out,
                             Enum_Status e_Status)
{
    (void)Prepared;
    if (e_Status != PE_OK) return e_Status;
    if (!Out->Flt && Out->Gate_Req.is_Permit && Window->PWM_Available_Mask == 63) {
        if (Out->Gate_Req.e_Gate == PE_GATE_PWM) {
            PWM_Cmp_Prepared_Step(&Out->Gate_Req.Duty, &RTE->PWM);
            RTE->PWM.is_Inhibit_Cmd = false;
        }
    } else if (Window->PWM_Available_Mask != 63) {
        RTE->Drive.is_Boot_Run_Pending = false;
        if (Out->Gate_Req.e_Gate == PE_GATE_BOOT) Out->Gate_Req = Empty_Out.Gate_Req;
    }
    return PE_OK;
}

/* 仅切版或撤销复位授权时生成私有帧。正常拍不分配副本。 */
static Enum_Status RTE_Adjusted_Step(Struct_Drive_RTE *RTE, const Struct_Drive_In *In,
                                     Struct_Drive_Out *Out, const Struct_Frame_Stamp *Stamp,
                                     Enum_Mtr_Path e_Path)
{
    Struct_Drive_In Adjusted_In;
    Frame_Prepare(&Adjusted_In, In, Stamp);
    return Drive_Ctrl_Active_Step(&RTE->Drive, &RTE->Active, &Adjusted_In, RTE->is_Spd_Due, Out, e_Path);
}

Enum_Status RTE_Path_Step(Struct_Drive_RTE *RTE, const Struct_Drive_In *In,
                          const Struct_Window_State *Window, Struct_Drive_Out *Out, Enum_Mtr_Path e_Path)
{
    Struct_Frame_Stamp Stamp;
    const Enum_Status e_Ready = Frame_Admission_Step(RTE, In, Window, Out, &Stamp, e_Path);
    if (e_Ready != PE_OK) return e_Ready;
    const Enum_Status e_Status = Stamp.Ver != In->Ver || Stamp.is_Rst_Authorized != In->is_Rst_Authorized ?
        RTE_Adjusted_Step(RTE, In, Out, &Stamp, e_Path) :
        Drive_Ctrl_Active_Step(&RTE->Drive, &RTE->Active, In, RTE->is_Spd_Due, Out, e_Path);
    return Drive_RTE_Finish(RTE, In, Window, Out, e_Status);
}

Enum_Status Drive_RTE_Step(Struct_Drive_RTE *RTE, const Struct_Drive_In *In,
                           const Struct_Window_State *Window, Struct_Drive_Out *Out)
{
    if (!RTE || !RTE->is_Init || !In || !Window || !Out) {
        if (Out) *Out = Empty_Out;
        if (RTE && RTE->is_Init) RTE->PWM.is_Inhibit_Cmd = true;
        return PE_INVALID;
    }
    return RTE_Path_Step(RTE, In, Window, Out, PE_PATH_FRAME);
}
