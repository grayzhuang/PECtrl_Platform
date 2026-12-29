/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file Drive_Ctrl.c
 * @brief 双三相整机反馈诊断、命令判定、运行状态转换与故障锁存。
 */

#include "Drive_Ctrl_Internal.h"
#include "Common/Diagnostic/Flt_Diag_Internal.h"
#include <math.h>

/** @brief 绑定失败时为可写实例留下配置故障，成功时进入共用冷建路径。 */
Enum_Status Drive_Ctrl_Init(Struct_Drive_State *State, uint32_t Inst, const Struct_Drive_Param *Param)
{
    if (!State) return PE_INVALID;
    if (!Inst || !Param || !Param->Ver || Param->Derived_Ver != Param->Ver) {
        static const Struct_Drive_State Invalid = {.Flt_Latched = PE_F_CONFIG};
        *State = Invalid;
        return PE_INVALID;
    }
    Drive_State_Init(State, Inst, Param);
    return PE_OK;
}

/** @brief 从完整零态写入实例身份、参数许可和初始休眠模式。 */
void Drive_State_Init(Struct_Drive_State *State, uint32_t Inst, const Struct_Drive_Param *Param)
{
    static const Struct_Drive_State Initial = {0};
    *State = Initial;
    State->Inst = Inst;
    State->Param = (Struct_Param_Permit){Inst, Param->Ver, Param->Cfg.e_Mtr, true};
    State->e_Mode = PE_SLEEP;
}

/** @brief 将本实例保存的许可与当前电机、参数版本和派生版本逐项配对。 */
bool Drive_Ctrl_Param_Matches(const Struct_Drive_State *State, const Struct_Drive_Param *Param)
{
    return State && Param && State->Param.is_Valid && State->Inst && Param->Ver &&
           State->Param.Inst == State->Inst && State->Param.e_Mtr == Param->Cfg.e_Mtr &&
           State->Param.Ver == Param->Ver && Param->Derived_Ver == Param->Ver;
}

/**
 * @brief 记录整机新模式和进入时刻，清除自举转运行的挂起标志。
 *
 * @param[in,out]  State   本实例的整机运行与故障状态
 * @param[in]      e_Mode  即将进入的整机模式
 * @param[in]      Now     当前时刻，μs
 */
static void Drive_Mode_Set(Struct_Drive_State *State, Enum_Drive_Mode e_Mode, uint32_t Now)
{
    State->e_Mode = e_Mode;
    State->Entered_Time = Now;
    State->is_Boot_Run_Pending = false;
}

/** @brief 只在首次进入故障态时清运行组，后续命中继续并入锁存字。 */
void Drive_Flt_Latch(Struct_Drive_State *State, uint32_t Cause, uint32_t Evt, uint32_t Now)
{
    if (!State->First_Cause) {
        State->First_Cause = Cause;
        State->First_Evt = Evt;
    }
    State->Flt_Latched |= Cause;
    if (State->e_Mode != PE_FAILURE) {
        Drive_Mode_Set(State, PE_FAILURE, Now);
        State->Drive_Cmd_Edge.is_Low_Rst = false;
        Mtr_Ctrl_Rst(&State->Ctrl);
    }
}

/** @brief 工程量路径只核对版本约定，原码路径额外比对两桥时标和历史样本。 */
bool Drive_Ctrl_ADC_Matches(const Struct_Drive_State *State, const Struct_Drive_In *In)
{
    const Struct_ADC_Quality *ADC_Quality = &In->ADC;
    if (!State->ADC_Ver) return !ADC_Quality->Ver;
    return ADC_Quality->Ver == State->ADC_Ver && ADC_Quality->Inst == State->Inst &&
           ADC_Quality->Inst == In->Inst && ADC_Quality->Evt == In->Evt && ADC_Quality->Sample == In->Sample &&
           ADC_Quality->Time == In->Time.Sample_Time[0] && ADC_Quality->Time == In->Time.Sample_Time[1] &&
           (!State->is_ADC_Seen || ADC_Quality->Sample != State->ADC_Sample);
}

/** @brief 读取本测点已完成恢复确认的标志，不重新计时。 */
static inline bool Flt_Recovered(const Struct_Flt_Confirm *State)
{
    /* 确认器仅在清故障并结束恢复计时后发布此位。 */
    return State->is_Release_OK;
}

/**
 * @brief 逐路检查反馈质量并推进运动、母线和相电流诊断。
 *
 * @param[in,out]  State       本实例的整机运行与故障状态
 * @param[in]      Param       已构建的整机参数组
 * @param[in]      In          本拍整机输入快照
 * @param[out]     Motion      本拍电角、转速及速度就绪标志
 * @param[in,out]  is_Healthy  各路反馈的综合恢复资格
 * @param[in]      e_Path      本地采集、外部快照或独立单元的调用来源
 *
 * @return 本拍反馈诊断得到的故障位掩码。
 *
 * @note 保护恢复资格逐路求交。位置失效时由此处丢弃测速历史，下一有效位置重新建立首样。
 */
static uint32_t Drive_Fbk_Diag_Step(Struct_Drive_State *State, const Struct_Drive_Param *Param,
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
    uint16_t Cur_Phs_Valid_Mask = In->Cur_Phs_Valid_Mask, Dc_Bus_Volt_Valid_Mask = In->Dc_Bus_Volt_Valid_Mask;
    if (!is_Matched) {
        Cur_Phs_Valid_Mask = Dc_Bus_Volt_Valid_Mask = 0;
    } else if (e_Path != PE_PATH_ACTIVE && is_Raw) {
        if (ADC_Quality->Reason) Cur_Phs_Valid_Mask = Dc_Bus_Volt_Valid_Mask = 0;
        else {
            Cur_Phs_Valid_Mask &= ADC_Quality->Received_Mask & ~(ADC_Quality->Failed_Mask |
                ADC_Quality->Sat_Mask | ADC_Quality->Low_Mask | ADC_Quality->High_Mask);
            Dc_Bus_Volt_Valid_Mask &= ~(ADC_Quality->Bus_Failed_Mask | ADC_Quality->Bus_Sat_Mask);
        }
    }
    if (e_Path == PE_PATH_UNIT) {
        if (!In->is_Service_Released) Flt |= PE_F_SERVICE;
        if (In->Trip_Bridge_Mask) Flt |= PE_F_TRIP;
        if (!In->is_Present) Flt |= PE_F_FRAME;
        if (In->Inst != State->Inst || In->Ver != Param->Ver) Flt |= PE_F_FRAME;
    }
    State->Trip_Bridge_Mask |= In->Trip_Bridge_Mask;
    if (Dc_Bus_Volt_Valid_Mask != 3) Flt |= PE_F_BUS;
    /* 共用标定，各自只消费本路证据。坏测点中断本路计时，不屏蔽另一母线。 */
    const Struct_Common_Flt_Cfg *Flt_Cfg = &Cfg->Common_Flt;
    for (unsigned j = 0; j < 2; ++j) {
        Struct_Bus_Flt *Bus = &State->Bus[j];
        const bool is_Valid = (Dc_Bus_Volt_Valid_Mask & (1U << j)) && (e_Path == PE_PATH_ACTIVE ||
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
    if (Cur_Phs_Valid_Mask & ~63U) Flt |= PE_F_SENSOR;
    const bool is_Calibrating = is_Raw ? !ADC_Quality->is_Offs_Ready : !In->is_Offs_OK &&
        (State->e_Mode == PE_SLEEP || State->e_Mode == PE_INIT || State->e_Mode == PE_ADC_CALIB);
    if (is_Raw && is_Calibrating && (State->e_Mode == PE_RUN || State->e_Mode == PE_BOOTSTRAP ||
                               State->e_Mode == PE_STANDBY)) Flt |= PE_F_CONFIG;
    /* 同一桥共用采样时刻，故障位和计时器仍按 ABC、UVW 六相独立维护。 */
    for (unsigned j = 0; j < 2; ++j) {
        for (unsigned k = 0; k < 3; ++k) {
            const unsigned i = 3U*j + k;
            const uint16_t Bit = (uint16_t)(1U << i);
            const float Amp = fabsf(In->Cur_Phs_Meas.X[i]);
            const bool is_Valid = (Cur_Phs_Valid_Mask & Bit) && (e_Path == PE_PATH_ACTIVE ||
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
            if (is_OK && Flt_Recovered(&State->Cur_Phs_Flt[i])) continue;
            Struct_Flt_Evidence Sample = {.e_Kind = is_Valid ? PE_NEW : PE_BREAK, .Tick = In->Time.Sample_Time[j],
                                 .is_Trip = is_Valid && Amp >= Cfg->Sustained, .is_Healthy = is_OK,
                                 .is_Detect = true, .is_Recover = true, .is_Force_Trip = is_Valid && Amp >= Cfg->Instant};
            Flt_Prot_Step(&State->Cur_Phs_Flt[i], &Sample, Cfg->On_Time, Cfg->Off_Time);
            if (State->Cur_Phs_Flt[i].is_Confirm) {
                Flt |= PE_F_PHASE;
                State->Over_Phs_Mask |= Bit;
            }
            *is_Healthy &= State->Cur_Phs_Flt[i].is_Release_OK;
        }
    }
    if (!In->is_Pos_Valid || !In->is_Present ||
        !Motion_Fbk_Step(&State->Motion, Param, In->Theta_Mech, In->Time.Pos_Time, Motion)) {
        static const Struct_Motion_State Rst = {0};
        static const Struct_Motion Stopped = {0};
        Flt |= PE_F_MOTION;
        State->Motion = Rst;
        if (e_Path == PE_PATH_ACTIVE) *Motion = Stopped;
    } else if (fabsf(State->Motion.Spd_Prot) >= Cfg->Spd_Max) Flt |= PE_F_SPEED;
    return Flt;
}

/**
 * @brief 按命令来源核对目标、限矩及直给授权。
 *
 * @param[in]  Drive_Cmd  本拍待处理的整机命令
 * @param[in]  e_Path     本地采集、外部快照或独立单元的调用来源
 *
 * @return 所选路径需要的载荷均有效时为 true。
 */
static bool Drive_Cmd_Payload_Valid(const Struct_Drive_Cmd *Drive_Cmd, Enum_Mtr_Path e_Path)
{
    /* 板端固定来源不传外来限矩。虚拟原码仅开放来源、目标和使能。 */
    if (e_Path == PE_PATH_ACTIVE)
        return (Drive_Cmd->e_Src == PE_TORQUE || Drive_Cmd->e_Src == PE_SPEED) && isfinite(Drive_Cmd->Target);
    if (!In_Range(0, Drive_Cmd->Trq_Lim)) return false;
    if (Drive_Cmd->e_Src == PE_DIRECT)
        return Drive_Cmd->is_Direct_Authorized && isfinite(Drive_Cmd->Direct.Dx) && isfinite(Drive_Cmd->Direct.Qx);
    return (Drive_Cmd->e_Src == PE_SPEED || Drive_Cmd->e_Src == PE_TORQUE) && isfinite(Drive_Cmd->Target);
}

/**
 * @brief 结合命令时效和来源更新边沿历史，区分新命令与保持帧。
 *
 * @param[in,out]  Edge      同一命令源的历史值和低电平记录
 * @param[in]      In        本拍整机输入快照
 * @param[in]      is_Fresh  本拍命令是否仍在有效期内
 * @param[in]      is_Board  是否按本地原码路径处理
 * @param[out]     is_Start  使能上升沿
 * @param[out]     is_Rst    复位上升沿
 *
 * @return 命令可供本拍消费或保持时为 true。
 *
 * @pre 两个边沿输出均以 false 初始化，重复保持命令不写入新边沿。
 */
static bool Drive_Cmd_Edge_Step(Struct_Drive_Cmd_Edge *Edge, const Struct_Drive_In *In, bool is_Fresh, bool is_Board,
                                bool *is_Start, bool *is_Rst)
{
    const Struct_Drive_Cmd *Drive_Cmd = &In->Drive_Cmd;
    if (is_Board && !In->is_Drive_Cmd_New) return is_Fresh;
    if (!is_Fresh) {
        *Edge = (Struct_Drive_Cmd_Edge){0};
        return false;
    }
    const bool is_Same_Owner = Edge->Owner == Drive_Cmd->Owner;
    if (!is_Board && is_Same_Owner) {
        const uint32_t Delta = Drive_Cmd->Sequence - Edge->Sequence;
        if (!Delta) {
            const Struct_Drive_Cmd *Prev = &Edge->Drive_Cmd;
            /* 只接受完全相同的保持值。同号换目标或刷新时刻都不是新命令。 */
            const bool is_Same = Prev->Time == Drive_Cmd->Time && Prev->is_Enb == Drive_Cmd->is_Enb &&
                Prev->is_Rst == Drive_Cmd->is_Rst && Prev->e_Src == Drive_Cmd->e_Src &&
                Prev->Trq_Lim.Low == Drive_Cmd->Trq_Lim.Low && Prev->Trq_Lim.High == Drive_Cmd->Trq_Lim.High &&
                (Drive_Cmd->e_Src == PE_DIRECT ?
                    (Prev->is_Direct_Authorized == Drive_Cmd->is_Direct_Authorized &&
                     Prev->Direct.Dx == Drive_Cmd->Direct.Dx && Prev->Direct.Qx == Drive_Cmd->Direct.Qx) :
                    Prev->Target == Drive_Cmd->Target);
            if (!is_Same) Edge->is_Low_Enb = Edge->is_Low_Rst = false;
            return is_Same;
        }
        if (Delta > UINT32_MAX/2U) {
            Edge->is_Low_Enb = Edge->is_Low_Rst = false;
            return false;
        }
    }
    *is_Start = is_Same_Owner && Edge->is_Low_Enb && Drive_Cmd->is_Enb;
    *is_Rst = is_Same_Owner && Edge->is_Low_Rst && Drive_Cmd->is_Rst;
    Edge->Owner = Drive_Cmd->Owner;
    Edge->Sequence = Drive_Cmd->Sequence;
    Edge->is_Seen = true;
    Edge->is_Low_Enb = !Drive_Cmd->is_Enb;
    Edge->is_Low_Rst = !Drive_Cmd->is_Rst && (!is_Board || !Drive_Cmd->is_Enb);
    if (!is_Board) Edge->Drive_Cmd = *Drive_Cmd;
    return true;
}

/**
 * @brief 按停机请求和充电计时推进自举状态。
 *
 * @param[in,out]  State    本实例的整机运行与故障状态
 * @param[in]      Cfg      产品原始配置
 * @param[in]      Now      当前时刻，μs
 * @param[in]      is_Stop  是否请求退出自举并返回待机
 *
 * @post 停机优先返回待机。否则充电计时到期后进入运行，交接拍的占空比由电机控制路径决定。
 */
static void Bootstrap_Step(Struct_Drive_State *State, const Struct_Drive_Cfg *Cfg,
                           uint32_t Now, bool is_Stop)
{
    if (is_Stop) Drive_Mode_Set(State, PE_STANDBY, Now);
    else if (Flt_Timeout(Now, State->Entered_Time, Cfg->Charge_Time)) Drive_Mode_Set(State, PE_RUN, Now);
}

#if PE_UNIT_TEST
Struct_UT_Cmd_Edge UT_Cmd_Edge;
#endif
/**
 * @brief 结合反馈恢复资格和命令边沿推进整机模式，记录本拍新增故障。
 *
 * 板端沿用采集端给出的命令有效性，外部帧还检查所有者和命令时限。
 * 待机启动要求新使能沿、非零目标、速度就绪和 PWM 已禁止。受控路径另查参数许可。
 * 进入自举或直接运行由产品配置决定。自举和运行期间换源、撤使能或复位均请求退出。
 *
 * @param[in,out]  State       本实例的整机运行与故障状态
 * @param[in]      Cfg         产品原始配置
 * @param[in]      In          本拍整机输入快照
 * @param[in]      is_Healthy  各路反馈的综合恢复资格
 * @param[in,out]  Out         读取本拍速度资格和已有故障，追加超时、链路或配置故障
 * @param[in]      e_Path      本地采集、外部快照或独立单元的调用来源
 *
 * @post 故障态仅在本拍无故障、恢复合格、已禁用、PWM 已禁止且有授权复位沿时才可回到初始化。
 *       板端锁存链路故障后须先恢复心跳。配置与服务故障不能经普通复位清除，首因独立保留。
 * @note 此处不生成门极请求。电机控制随后处理请求，故障收尾再确定对外模式与锁存记录。
 */
static void Drive_State_Step(Struct_Drive_State *State, const Struct_Drive_Cfg *Cfg,
                             const Struct_Drive_In *In, bool is_Healthy, Struct_Drive_Out *Out,
                             Enum_Mtr_Path e_Path)
{
    const Struct_Drive_Cmd *Drive_Cmd = &In->Drive_Cmd;
    const uint32_t Now = In->Now;
    bool is_Start = false, is_Rst = false;
    const bool is_Board = e_Path == PE_PATH_ACTIVE && In->e_Cmd_Input != PE_INPUT_OTHER;
    const bool is_Fresh = is_Board ? Drive_Cmd->is_Valid : e_Path == PE_PATH_ACTIVE ||
                       (Drive_Cmd->is_Valid && Drive_Cmd->Owner && Now - Drive_Cmd->Time < Cfg->Cmd_Time);
    const bool is_Link = Drive_Cmd_Edge_Step(&State->Drive_Cmd_Edge, In, is_Fresh, is_Board, &is_Start, &is_Rst);
#if PE_UNIT_TEST
    UT_Cmd_Edge = (Struct_UT_Cmd_Edge){In->Inst, In->Evt, is_Start, is_Rst};
#endif
    const bool is_Active = State->e_Mode == PE_RUN || State->e_Mode == PE_BOOTSTRAP;
    bool is_Stop = !Drive_Cmd->is_Enb || Drive_Cmd->is_Rst || State->Owner != Drive_Cmd->Owner ||
                      State->e_Src != Drive_Cmd->e_Src;
    if (!is_Board && is_Active && !is_Link) Out->Flt |= PE_F_LINK;
    /* 协议和载荷分别定责。仅在当前状态要消费载荷时接收一次。 */
    if ((is_Active && !is_Stop) || (State->e_Mode == PE_STANDBY && is_Start && !Drive_Cmd->is_Rst)) {
        if (is_Board ? Cfg->Cur_Cmd_Cfg.Trq_Lim.Low == Cfg->Cur_Cmd_Cfg.Trq_Lim.High :
            !Drive_Cmd_Payload_Valid(Drive_Cmd, e_Path)) {
            /* 无效载荷不启动。运行中按已有退运路径撤权，重新启动仍需新使能沿。 */
            is_Start = false;
            is_Stop = true;
        } else if (!is_Active) {
            is_Start = Drive_Cmd->e_Src == PE_DIRECT ?
                    Drive_Cmd->Direct.Dx != 0 || Drive_Cmd->Direct.Qx != 0 : Drive_Cmd->Target != 0;
        }
    }
    const bool is_Startup = State->e_Mode == PE_INIT || State->e_Mode == PE_ADC_CALIB;
    const uint32_t Time_Lim = is_Startup && Cfg->Startup_Timeout ? Cfg->Startup_Timeout : Cfg->Timeout;
    if ((is_Startup || (State->e_Mode == PE_RUN && !State->Ctrl.is_Cur_Cmd_Published)) &&
        Flt_Timeout(Now, State->Entered_Time, Time_Lim)) Out->Flt |= PE_F_TIMEOUT;
    if (State->Flt_Latched || Out->Flt) {
        const bool is_Lost = is_Board && In->is_Heartbeat_Lost && (State->Flt_Latched & PE_F_LINK);
        if (State->e_Mode == PE_FAILURE && !Out->Flt && is_Healthy && is_Rst &&
            !is_Lost && !Drive_Cmd->is_Enb && In->is_Rst_Authorized && In->is_PWM_Inhibited &&
            !(State->Flt_Latched & (PE_F_CONFIG | PE_F_SERVICE))) {
            State->Flt_Latched = 0;
            State->Bus_Latched = 0;
            /* E0 的相别仅覆盖本次锁存。原首因与真实 OST 证据独立保留。 */
            if (is_Board) State->Bad_Phs_Mask = State->Over_Phs_Mask = 0;
            State->Drive_Cmd_Edge = (Struct_Drive_Cmd_Edge){0};
            Drive_Mode_Set(State, PE_INIT, Now);
        } else if (Out->Flt || is_Lost) State->Drive_Cmd_Edge.is_Low_Rst = false;
        return;
    }
    switch (State->e_Mode) {
    case PE_SLEEP:
        Drive_Mode_Set(State, PE_INIT, Now);
        break;
    case PE_INIT:
        if (In->is_Self_Test_OK && In->is_PWM_Inhibited) Drive_Mode_Set(State, PE_ADC_CALIB, Now);
        break;
    case PE_ADC_CALIB:
        if (In->is_Offs_OK && In->is_PWM_Inhibited) Drive_Mode_Set(State, PE_STANDBY, Now);
        break;
    case PE_STANDBY:
        if (is_Link && is_Start && !Drive_Cmd->is_Rst && In->is_PWM_Inhibited && Out->Motion.is_Spd_Ready) {
            /* 独立入口已经配对。受控路径仅在申请启动时消费已发布的许可。 */
            if (e_Path != PE_PATH_UNIT && !State->Param.is_Valid) {
                Out->Flt |= PE_F_CONFIG;
                break;
            }
            State->Owner = Drive_Cmd->Owner;
            State->e_Src = Drive_Cmd->e_Src;
            Drive_Mode_Set(State, Cfg->is_Bootstrap ? PE_BOOTSTRAP : PE_RUN, Now);
        }
        break;
    case PE_BOOTSTRAP:
        Bootstrap_Step(State, Cfg, Now, is_Stop);
        break;
    case PE_RUN:
        if (is_Stop) Drive_Mode_Set(State, PE_STANDBY, Now);
        break;
    default:
        Out->Flt |= PE_F_CONFIG;
        break;
    }
}

/** @brief 先保存拍初转速，再推进反馈和状态机，待电机计算结束后统一收尾。 */
Enum_Status Drive_Ctrl_Active_Step(Struct_Drive_State *State, const Struct_Drive_Param *Param,
                                   const Struct_Drive_In *In, bool is_Spd_Due, Struct_Drive_Out *Out,
                                   Enum_Mtr_Path e_Path)
{
    const float Old_Spd = State->Motion.Spd_Ctrl_Fil_2.Value;
    const Enum_Drive_Mode e_Pre = State->e_Mode;
    bool is_Healthy = true;
    Out->Flt |= Drive_Fbk_Diag_Step(State, Param, In, &Out->Motion, &is_Healthy, e_Path);
    Drive_State_Step(State, &Param->Cfg, In, is_Healthy, Out, e_Path);
    Out->Flt |= State->Flt_Latched;
    const bool is_Boot_Run_Entry = e_Pre == PE_BOOTSTRAP && State->e_Mode == PE_RUN;
    Mtr_Ctrl_Path_Step(State, Param, In, is_Spd_Due, Old_Spd, is_Boot_Run_Entry, Out,
                e_Path == PE_PATH_ACTIVE ? PE_PATH_ACTIVE : PE_PATH_FRAME);
    /* 等晚到的计算故障归并后再判定正常停机，保留拍初积分供观察。 */
    Drive_Flt_Finish(State, In, Out);
    if (State->e_Mode == PE_STANDBY && e_Pre == PE_RUN) Mtr_Ctrl_Rst(&State->Ctrl);
    return PE_OK;
}

/** @brief 先建立空输出，将可诊断的绑定失配并入本拍故障，再进入共用控制路径。 */
Enum_Status Drive_Ctrl_Step(Struct_Drive_State *State, const Struct_Drive_Param *Param,
                            const Struct_Drive_In *In, bool is_Spd_Due, Struct_Drive_Out *Out)
{
    static const Struct_Drive_Out Empty = {0};
    if (!Out) return PE_INVALID;
    *Out = Empty;
    if (!In) return PE_INVALID;
    if (!Drive_Ctrl_Param_Matches(State, Param)) {
        if (!State || !Param || !State->Inst || !Param->Ver) return PE_INVALID;
        Out->Flt = PE_F_CONFIG;
    }
    return Drive_Ctrl_Active_Step(State, Param, In, is_Spd_Due, Out, PE_PATH_UNIT);
}

#if PE_UNIT_TEST
/** @brief 直接转交正式反馈诊断结果，不执行状态机和电机调节。 */
bool UT_Drive_Ctrl_Fbk_Step(Struct_Drive_State *State, const Struct_Drive_Param *Param,
                            const Struct_Drive_In *In, Struct_Drive_Out *Out)
{
    bool is_Healthy = true;
    Out->Flt = Drive_Fbk_Diag_Step(State, Param, In, &Out->Motion, &is_Healthy, PE_PATH_UNIT);
    return is_Healthy;
}
#endif

/** @brief 由分桥确认器补记首次过欠压事件，再汇总锁存并同步输出模式。 */
void Drive_Flt_Finish(Struct_Drive_State *State, const Struct_Drive_In *In, Struct_Drive_Out *Out)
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
