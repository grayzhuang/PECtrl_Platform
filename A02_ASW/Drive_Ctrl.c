/* SPDX-License-Identifier: Apache-2.0 */
#include "Drive_Ctrl_Internal.h"
#include "Flt_Diag_Internal.h"
#include <math.h>

Enum_Status Drive_Ctrl_Init(Struct_Drive_State *State, uint32_t Inst, const Struct_Drive_Param *Param)
{
    if (!State) return PE_INVALID;
    if (!Inst || !Param || !Param->Ver || Param->Derived_Ver != Param->Ver) {
        static const Struct_Drive_State Invalid = {.Flt_Latched = PE_F_CONFIG};
        *State = Invalid;
        return PE_INVALID;
    }
    Mtr_Ctrl_Init(State, Inst, Param);
    return PE_OK;
}

void Mtr_Ctrl_Init(Struct_Drive_State *State, uint32_t Inst, const Struct_Drive_Param *Param)
{
    static const Struct_Drive_State Initial = {0};
    *State = Initial;
    State->Inst = Inst;
    State->Param = (Struct_Param_Permit){Inst, Param->Ver, Param->Cfg.e_Mtr, true};
    State->e_Mode = PE_SLEEP;
}

bool Drive_Ctrl_Param_Valid(const Struct_Drive_State *State, const Struct_Drive_Param *Param)
{
    return State && Param && State->Param.is_Valid && State->Inst && Param->Ver &&
           State->Param.Inst == State->Inst && State->Param.e_Mtr == Param->Cfg.e_Mtr &&
           State->Param.Ver == Param->Ver && Param->Derived_Ver == Param->Ver;
}

static void Drive_Mode_Set(Struct_Drive_State *State, Enum_Drive_Mode e_Mode, uint32_t Now)
{
    State->e_Mode = e_Mode;
    State->Entered_Time = Now;
}

void Drive_Flt_Latch(Struct_Drive_State *State, uint32_t Cause, uint32_t Evt, uint32_t Now)
{
    if (!State->First_Cause) {
        State->First_Cause = Cause;
        State->First_Evt = Evt;
    }
    State->Flt_Latched |= Cause;
    if (State->e_Mode != PE_FAILURE) {
        Drive_Mode_Set(State, PE_FAILURE, Now);
        State->Edges.is_Low_Rst = false;
        Mtr_Ctrl_Rst(&State->Ctrl);
    }
}

bool Drive_Ctrl_ADC_Matches(const Struct_Drive_State *State, const Struct_Drive_In *In)
{
    const Struct_ADC_Quality *ADC_Quality = &In->ADC;
    if (!State->ADC_Ver) return !ADC_Quality->Ver;
    return ADC_Quality->Ver == State->ADC_Ver && ADC_Quality->Inst == State->Inst &&
           ADC_Quality->Inst == In->Inst && ADC_Quality->Evt == In->Evt && ADC_Quality->Sample == In->Sample &&
           ADC_Quality->Time == In->Time.Sample_Time[0] && ADC_Quality->Time == In->Time.Sample_Time[1] &&
           (!State->is_ADC_Seen || ADC_Quality->Sample != State->ADC_Sample);
}

/* 只用于本地构造的证据。healthy 已蕴含 NEW、无强制动作、无间断且允许恢复。 */
static inline bool Flt_Recovered(const Struct_Flt_Confirm *State)
{
    /* 确认器仅在清故障并结束恢复计时后发布此位。 */
    return State->is_Release_OK;
}

static uint32_t Fbk_Diag_Step(Struct_Drive_State *State, const Struct_Drive_Param *Param,
                              const Struct_Drive_In *In, Struct_Motion *Motion, bool *is_Healthy,
                              Enum_Mtr_Path e_Path)
{
    const Struct_Drive_Cfg *Cfg = &Param->Cfg;
    uint32_t Flt = 0;
    const Struct_ADC_Quality *ADC_Quality = &In->ADC;
    const bool is_Raw = State->ADC_Ver != 0 || ADC_Quality->Ver != 0;
    /* 本地采集已同时写入两份身份。跨来源的版本和已消费样本仍依赖历史。 */
    const bool is_Matched = !is_Raw || (In->is_Present && (e_Path == PE_PATH_ACTIVE ?
        ADC_Quality->Ver == State->ADC_Ver && (!State->is_ADC_Seen || In->Sample != State->ADC_Sample) :
        Drive_Ctrl_ADC_Matches(State, In)));
    if (!is_Matched) Flt |= PE_F_FRAME;
    if (is_Raw && is_Matched) {
        State->ADC_Sample = In->Sample;
        State->is_ADC_Seen = true;
    }
    /* 工程量入口以既有有效位声明质量。原码入口还须核对同帧证据，坏相不屏蔽好相。 */
    uint16_t Cur_Mask = In->Valid_Mask, Bus_Mask = In->Bus_Mask;
    if (!is_Matched) {
        Cur_Mask = Bus_Mask = 0;
    } else if (e_Path != PE_PATH_ACTIVE && is_Raw) {
        if (ADC_Quality->Reason) Cur_Mask = Bus_Mask = 0;
        else {
            Cur_Mask &= ADC_Quality->Received_Mask & ~(ADC_Quality->Failed_Mask | ADC_Quality->Sat_Mask | ADC_Quality->Low_Mask | ADC_Quality->High_Mask);
            Bus_Mask &= ~(ADC_Quality->Bus_Failed_Mask | ADC_Quality->Bus_Sat_Mask);
        }
    }
    if (e_Path == PE_PATH_UNIT) {
        if (!In->is_Service_Released) Flt |= PE_F_SERVICE;
        if (In->Trip_Mask) Flt |= PE_F_TRIP;
        if (!In->is_Present) Flt |= PE_F_FRAME;
        if (In->Inst != State->Inst || In->Ver != Param->Ver) Flt |= PE_F_COMMAND;
    }
    State->Trip_Bridge_Mask |= In->Trip_Mask;
    if (Bus_Mask != 3) Flt |= PE_F_BUS;
    /* 共用标定，各自只消费本路证据。坏测点中断本路计时，不屏蔽另一母线。 */
    const Struct_Common_Flt_Cfg *Flt_Cfg = &Cfg->Common_Flt;
    for (unsigned j = 0; j < 2; ++j) {
        Struct_Bus_Flt *Bus = &State->Bus[j];
        const bool is_Valid = (Bus_Mask & (1U << j)) && (e_Path == PE_PATH_ACTIVE ||
                           (In->is_Present && isfinite(In->Dc_Bus_Volt_Meas[j])));
        if (!is_Valid) Flt |= PE_F_BUS;
        const bool is_Low = is_Valid && In->Dc_Bus_Volt_Meas[j] <= Flt_Cfg->Dc_Bus_Under_Volt;
        const bool is_High = is_Valid && In->Dc_Bus_Volt_Meas[j] >= Flt_Cfg->Dc_Bus_Over_Volt;
        const bool is_Check_Low = !is_Valid || is_Low || !Flt_Recovered(&Bus->Under);
        const bool is_Check_High = !is_Valid || is_High || !Flt_Recovered(&Bus->Over);
        if (!is_Check_Low && !is_Check_High) continue;
        Struct_Flt_Evidence Sample = {.e_Kind = is_Valid ? PE_NEW : PE_BREAK, .Tick = In->Time.Sample_Time[j],
                             .is_Detect = true, .is_Recover = true, .is_Trip = is_Low, .is_Healthy = is_Valid && !is_Low};
        if (is_Check_Low) Flt_Prot_Step(&Bus->Under, &Sample, Flt_Cfg->On_Time, Flt_Cfg->Off_Time);
        Sample.is_Trip = is_High;
        Sample.is_Healthy = is_Valid && !is_High;
        if (is_Check_High) Flt_Prot_Step(&Bus->Over, &Sample, Flt_Cfg->On_Time, Flt_Cfg->Off_Time);
        if (Bus->Under.is_Confirm) Flt |= PE_F_UNDER;
        if (Bus->Over.is_Confirm) Flt |= PE_F_OVER;
        *is_Healthy &= Bus->Under.is_Release_OK && Bus->Over.is_Release_OK;
    }
    if (Cur_Mask & ~63U) Flt |= PE_F_SENSOR;
    const bool is_Calibrating = is_Raw ? !ADC_Quality->is_Offs_Ready : !In->is_Offs_OK &&
        (State->e_Mode == PE_SLEEP || State->e_Mode == PE_INIT || State->e_Mode == PE_CALIB);
    if (is_Raw && is_Calibrating && (State->e_Mode == PE_RUN || State->e_Mode == PE_BOOTSTRAP ||
                               State->e_Mode == PE_STANDBY)) Flt |= PE_F_CONFIG;
    /* 同一桥共用采样时刻，故障位和计时器仍按 ABC、UVW 六相独立维护。 */
    for (unsigned j = 0; j < 2; ++j) {
        for (unsigned k = 0; k < 3; ++k) {
            const unsigned i = 3U*j + k;
            const uint16_t Bit = (uint16_t)(1U << i);
            const float Amp = fabsf(In->Phs.X[i]);
            const bool is_Valid = (Cur_Mask & Bit) && (e_Path == PE_PATH_ACTIVE ||
                               (In->is_Present && In->Identity[i] == i && isfinite(Amp)));
            if (!is_Valid) {
                Flt |= PE_F_SENSOR;
                State->Bad_Phs_Mask |= Bit;
            }
            /* 未校正的电流不累计过流或恢复证据。 */
            if (is_Calibrating && is_Valid) {
                *is_Healthy = false;
                continue;
            }
            const bool is_OK = is_Valid && Amp < Cfg->Release && (!is_Raw || (ADC_Quality->Recovery_Mask & Bit));
            if (is_OK && Flt_Recovered(&State->Phs[i])) continue;
            Struct_Flt_Evidence Sample = {.e_Kind = is_Valid ? PE_NEW : PE_BREAK, .Tick = In->Time.Sample_Time[j],
                                 .is_Trip = is_Valid && Amp >= Cfg->Sustained, .is_Healthy = is_OK,
                                 .is_Detect = true, .is_Recover = true, .is_Force_Trip = is_Valid && Amp >= Cfg->Instant};
            Flt_Prot_Step(&State->Phs[i], &Sample, Cfg->On_Time, Cfg->Off_Time);
            if (State->Phs[i].is_Confirm) {
                Flt |= PE_F_PHASE;
                State->Over_Phs_Mask |= Bit;
            }
            *is_Healthy &= State->Phs[i].is_Release_OK;
        }
    }
    if (!In->is_Pos_Valid || !In->is_Present ||
        !Motion_Fbk_Step(&State->Motion, Param, In->Mech_Ang, In->Time.Pos_Time, Motion)) {
        static const Struct_Motion_State Rst = {0};
        static const Struct_Motion Stopped = {0};
        Flt |= PE_F_MOTION;
        State->Motion = Rst;
        if (e_Path == PE_PATH_ACTIVE) *Motion = Stopped;
    } else if (fabsf(Motion->Spd) >= Cfg->Spd_Max) Flt |= PE_F_SPEED;
    return Flt;
}

static bool Cmd_Valid(const Struct_Drive_Cmd *Cmd, Enum_Mtr_Path e_Path)
{
    /* 板端固定来源不传外来限矩。虚拟原码仅开放来源、目标和使能。 */
    if (e_Path == PE_PATH_ACTIVE)
        return (Cmd->e_Src == PE_TORQUE || Cmd->e_Src == PE_SPEED) && isfinite(Cmd->Target);
    if (!In_Range(0, Cmd->Trq)) return false;
    if (Cmd->e_Src == PE_DIRECT)
        return Cmd->is_Direct_Authorized && isfinite(Cmd->Direct.Dx) && isfinite(Cmd->Direct.Qx);
    return (Cmd->e_Src == PE_SPEED || Cmd->e_Src == PE_TORQUE) && isfinite(Cmd->Target);
}

/* 重复读同源有效命令可以保持，但不能生成第二个沿或刷新年龄。 */
static bool Cmd_Edge_Step(Struct_Cmd_Edge *Edge, const Struct_Drive_Cmd *Cmd, bool is_Fresh,
                          bool *is_Start, bool *is_Rst)
{
    if (!is_Fresh) {
        *Edge = (Struct_Cmd_Edge){0};
        return false;
    }
    const bool is_Same_Owner = Edge->Owner == Cmd->Owner;
    if (is_Same_Owner) {
        const uint32_t Delta = Cmd->Sequence - Edge->Sequence;
        if (!Delta) {
            const Struct_Drive_Cmd *Old = &Edge->Cmd;
            /* 只接受完全相同的保持值。同号换目标或刷新时刻都不是新命令。 */
            const bool is_Same = Old->Time == Cmd->Time && Old->is_Enb == Cmd->is_Enb &&
                Old->is_Rst == Cmd->is_Rst && Old->e_Src == Cmd->e_Src &&
                Old->Trq.Low == Cmd->Trq.Low && Old->Trq.High == Cmd->Trq.High &&
                (Cmd->e_Src == PE_DIRECT ?
                    (Old->is_Direct_Authorized == Cmd->is_Direct_Authorized &&
                     Old->Direct.Dx == Cmd->Direct.Dx && Old->Direct.Qx == Cmd->Direct.Qx) :
                    Old->Target == Cmd->Target);
            if (!is_Same) Edge->is_Low_Enb = Edge->is_Low_Rst = false;
            return is_Same;
        }
        if (Delta > UINT32_MAX/2U) {
            Edge->is_Low_Enb = Edge->is_Low_Rst = false;
            return false;
        }
    }
    *is_Start = is_Same_Owner && Edge->is_Low_Enb && Cmd->is_Enb;
    *is_Rst = is_Same_Owner && Edge->is_Low_Rst && Cmd->is_Rst;
    Edge->Owner = Cmd->Owner;
    Edge->Sequence = Cmd->Sequence;
    Edge->is_Seen = true;
    Edge->is_Low_Enb = !Cmd->is_Enb;
    Edge->is_Low_Rst = !Cmd->is_Rst;
    Edge->Cmd = *Cmd;
    return true;
}

static void Bootstrap_Step(Struct_Drive_State *State, const Struct_Drive_Cfg *Cfg,
                           const Struct_Drive_In *In, bool is_Stop, uint32_t *Flt)
{
    Struct_Bootstrap *Bootstrap = &State->Bootstrap;
    const bool is_Match = In->Bootstrap_ID == Bootstrap->ID;
    const uint32_t Now = In->Now;
    Bootstrap->is_Cancelled |= is_Stop;
    if (Flt_Timeout(Now, State->Entered_Time, Cfg->Total_Time) ||
        (Bootstrap->is_Exiting && Flt_Timeout(Now, Bootstrap->Exit_Time, Cfg->Exit_Time))) {
        *Flt |= PE_F_TIMEOUT;
    } else if (Bootstrap->is_Exiting) {
        if (is_Match && In->Exited_Mask == 3 && In->is_Inhibited)
            Drive_Mode_Set(State, Bootstrap->is_Cancelled ? PE_STANDBY : PE_RUN, Now);
    } else {
        if (!is_Match || In->Charging_Mask != 3) Bootstrap->is_Charging = false;
        else if (!Bootstrap->is_Charging) {
            Bootstrap->is_Charging = true;
            Bootstrap->Start_Time = Now;
        }
        if (is_Stop || (Bootstrap->is_Charging && Flt_Timeout(Now, Bootstrap->Start_Time, Cfg->Charge_Time))) {
            Bootstrap->is_Exiting = true;
            Bootstrap->Exit_Time = Now;
        }
    }
}

static void Drive_State_Step(Struct_Drive_State *State, const Struct_Drive_Cfg *Cfg,
                             const Struct_Drive_In *In, bool is_Healthy, Struct_Drive_Out *Out,
                             Enum_Mtr_Path e_Path)
{
    const Struct_Drive_Cmd *Cmd = &In->Cmd;
    const uint32_t Now = In->Now;
    bool is_Start = false, is_Rst = false;
    const bool is_Fresh = e_Path == PE_PATH_ACTIVE ||
                       (Cmd->is_Valid && Cmd->Owner && Now - Cmd->Time < Cfg->Cmd_Time);
    const bool is_Link = Cmd_Edge_Step(&State->Edges, Cmd, is_Fresh, &is_Start, &is_Rst);
    const bool is_Active = State->e_Mode == PE_RUN || State->e_Mode == PE_BOOTSTRAP;
    const bool is_Stop = !Cmd->is_Enb || Cmd->is_Rst || State->Owner != Cmd->Owner ||
                      State->e_Src != Cmd->e_Src;
    if (is_Active && !is_Link) Out->Flt |= PE_F_LINK;
    /* 协议和载荷分别定责。仅在当前状态要消费载荷时接收一次。 */
    if ((is_Active && !is_Stop) || (State->e_Mode == PE_STANDBY && is_Start && !Cmd->is_Rst)) {
        if (!Cmd_Valid(Cmd, e_Path)) {
            if (is_Active) Out->Flt |= PE_F_COMMAND;
            else is_Start = false;
        } else if (!is_Active) {
            is_Start = Cmd->e_Src == PE_DIRECT ?
                    Cmd->Direct.Dx != 0 || Cmd->Direct.Qx != 0 : Cmd->Target != 0;
        }
    }
    const bool is_Startup = State->e_Mode == PE_INIT || State->e_Mode == PE_CALIB;
    const uint32_t Time_Lim = is_Startup && Cfg->Startup_Timeout ? Cfg->Startup_Timeout : Cfg->Timeout;
    if ((is_Startup || (State->e_Mode == PE_RUN && !State->Ctrl.is_Published)) &&
        Flt_Timeout(Now, State->Entered_Time, Time_Lim)) Out->Flt |= PE_F_TIMEOUT;
    if (State->Flt_Latched || Out->Flt) {
        if (State->e_Mode == PE_FAILURE && !Out->Flt && is_Healthy && is_Rst &&
            !Cmd->is_Enb && In->is_Rst_Authorized && In->is_Inhibited &&
            !(State->Flt_Latched & (PE_F_CONFIG | PE_F_SERVICE))) {
            State->Flt_Latched = 0;
            State->Bus_Latched = 0;
            State->Edges = (Struct_Cmd_Edge){0};
            Drive_Mode_Set(State, PE_INIT, Now);
        } else if (Out->Flt) State->Edges.is_Low_Rst = false;
        return;
    }
    switch (State->e_Mode) {
    case PE_SLEEP:
        Drive_Mode_Set(State, PE_INIT, Now);
        break;
    case PE_INIT:
        if (In->is_Self_Test_OK && In->is_Inhibited) Drive_Mode_Set(State, PE_CALIB, Now);
        break;
    case PE_CALIB:
        if (In->is_Offs_OK && In->is_Inhibited) Drive_Mode_Set(State, PE_STANDBY, Now);
        break;
    case PE_STANDBY:
        if (is_Link && is_Start && !Cmd->is_Rst && In->is_Inhibited && Out->Motion.is_Ready) {
            /* 独立入口已经配对。受控路径仅在申请启动时消费已发布的许可。 */
            if (e_Path != PE_PATH_UNIT && !State->Param.is_Valid) {
                Out->Flt |= PE_F_CONFIG;
                break;
            }
            State->Owner = Cmd->Owner;
            State->e_Src = Cmd->e_Src;
            State->Bootstrap = (Struct_Bootstrap){0};
            if (Cfg->is_Bootstrap) State->Bootstrap.ID = In->Evt;
            Drive_Mode_Set(State, Cfg->is_Bootstrap ? PE_BOOTSTRAP : PE_RUN, Now);
        }
        break;
    case PE_BOOTSTRAP:
        Bootstrap_Step(State, Cfg, In, is_Stop, &Out->Flt);
        break;
    case PE_RUN:
        if (is_Stop) Drive_Mode_Set(State, PE_STANDBY, Now);
        break;
    default:
        Out->Flt |= PE_F_CONFIG;
        break;
    }
}

Enum_Status Drive_Ctrl_Active_Step(Struct_Drive_State *State, const Struct_Drive_Param *Param,
                                   const Struct_Drive_In *In, bool is_Spd_Due, Struct_Drive_Out *Out,
                                   Enum_Mtr_Path e_Path)
{
    const float Old_Spd = State->Motion.Spd.Value;
    const Enum_Drive_Mode e_Pre = State->e_Mode;
    bool is_Healthy = true;
    Out->Flt |= Fbk_Diag_Step(State, Param, In, &Out->Motion, &is_Healthy, e_Path);
    Drive_State_Step(State, &Param->Cfg, In, is_Healthy, Out, e_Path);
    Out->Flt |= State->Flt_Latched;
    Mtr_Ctrl_Path_Step(State, Param, In, is_Spd_Due, Old_Spd, Out,
                e_Path == PE_PATH_ACTIVE ? PE_PATH_ACTIVE : PE_PATH_FRAME);
    /* 等晚到的计算故障归并后再判定正常停机，保留拍初积分供观察。 */
    Drive_Ctrl_Latch(State, In, Out);
    if (State->e_Mode == PE_STANDBY && e_Pre == PE_RUN) Mtr_Ctrl_Rst(&State->Ctrl);
    return PE_OK;
}

Enum_Status Drive_Ctrl_Step(Struct_Drive_State *State, const Struct_Drive_Param *Param,
                            const Struct_Drive_In *In, bool is_Spd_Due, Struct_Drive_Out *Out)
{
    static const Struct_Drive_Out Empty = {0};
    if (!Out) return PE_INVALID;
    *Out = Empty;
    if (!In) return PE_INVALID;
    if (!Drive_Ctrl_Param_Valid(State, Param)) {
        if (!State || !Param || !State->Inst || !Param->Ver) return PE_INVALID;
        Out->Flt = PE_F_CONFIG;
    }
    return Drive_Ctrl_Active_Step(State, Param, In, is_Spd_Due, Out, PE_PATH_UNIT);
}

bool Drive_Ctrl_Fbk_Step(Struct_Drive_State *State, const Struct_Drive_Param *Param,
                         const Struct_Drive_In *In, Struct_Drive_Out *Out)
{
    bool is_Healthy = true;
    Out->Flt = Fbk_Diag_Step(State, Param, In, &Out->Motion, &is_Healthy, PE_PATH_UNIT);
    return is_Healthy;
}

void Drive_Ctrl_Latch(Struct_Drive_State *State, const Struct_Drive_In *In, Struct_Drive_Out *Out)
{
    if (!Out->Flt) {
        Out->e_Mode = State->e_Mode;
        return;
    }
    /* 仅根据分路确认结果锁存。不同母线同类故障也要分别记录首拍。 */
    if (Out->Flt & (PE_F_UNDER | PE_F_OVER)) {
        for (unsigned j = 0; j < 2; ++j) {
            Struct_Bus_Flt *Bus = &State->Bus[j];
            const uint16_t Under = j ? PE_BUS_UVW_UNDER : PE_BUS_ABC_UNDER;
            const uint16_t Over = j ? PE_BUS_UVW_OVER : PE_BUS_ABC_OVER;
            if (Bus->Under.is_Confirm && !(State->Bus_Latched & Under)) {
                Bus->First_Under_Evt = In->Evt;
                State->Bus_Latched |= Under;
            }
            if (Bus->Over.is_Confirm && !(State->Bus_Latched & Over)) {
                Bus->First_Over_Evt = In->Evt;
                State->Bus_Latched |= Over;
            }
        }
    }
    Drive_Flt_Latch(State, Out->Flt, In->Evt, In->Now);
    Out->e_Mode = PE_FAILURE;
}
