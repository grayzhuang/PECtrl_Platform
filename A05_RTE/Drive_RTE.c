/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file Drive_RTE.c
 * @brief 双三相整机的帧准入、速度分频、参数切换与执行请求交接。
 */

#include "Drive_RTE_Internal.h"
#include "Drive_Ctrl_Internal.h"
#include "BSW_Service_Internal.h"
#include <math.h>

/** @brief 将通用计数上限及端点策略传入目标共用的初始化入口。 */
Enum_Status Drive_RTE_Init(Struct_Drive_RTE *RTE, const Struct_Drive_Cfg *Cfg, uint32_t Inst,
                           uint32_t Now, uint32_t Clk)
{
    if (!RTE) return PE_INVALID;
    return Drive_RTE_PWM_Init(RTE, Cfg, Inst, Now, Clk, 10000U, false);
}

/** @brief 在禁止输出的初态下构建活动组，求硬限与驱动计数域的交集。 */
Enum_Status Drive_RTE_PWM_Init(Struct_Drive_RTE *RTE, const Struct_Drive_Cfg *Cfg, uint32_t Inst,
                               uint32_t Now, uint32_t Clk, uint16_t Top, bool is_Interior)
{
    const Struct_Drive_Cfg Local_Cfg = Cfg ? *Cfg : (Struct_Drive_Cfg){.e_Mtr = MTR_NONE};
    static const Struct_Drive_RTE Initial = {.is_Init = false};
    *RTE = Initial;
    RTE->PWM.is_Inhibit_Cmd = true;
    if (!Inst || !Clk || !ASW_Param_Build(&Local_Cfg, 1, &RTE->Param_Bank.Param[0]) ||
        !PWM_Cmp_Lim_Prepare(RTE->Param_Bank.Param[0].Cfg.Bridge, Top, &RTE->PWM.Lim)) goto Invalid;
    if (is_Interior) {
        /* 初始化时与驱动允许的计数取交集，快环直接使用本实例的上下界。 */
        Struct_PWM_Lim *Cmp_Lim = &RTE->PWM.Lim;
        for (int j = 0; j < 2; ++j) {
            if (Cmp_Lim->Low[j] == 0) Cmp_Lim->Low[j] = 1;
            if (Cmp_Lim->High[j] == Top) Cmp_Lim->High[j] = Top - 1U;
            if (Cmp_Lim->Low[j] > Cmp_Lim->High[j]) goto Invalid;
        }
    }
    Drive_State_Init(&RTE->Drive, Inst, Param_Active_Get(RTE));
    RTE->PWM.Top = Top;
    RTE->Param_Bank.Param[1] = RTE->Param_Bank.Param[0];
    RTE->Start_Time = Now;
    RTE->Clk = Clk;
    RTE->is_Init = true;
    return PE_OK;
Invalid:
    RTE->Drive.Flt_Latched = PE_F_CONFIG;
    return PE_INVALID;
}

/** @brief 重置首帧资格与分频计数，跨重建保留首次故障及其事件号。 */
void Drive_RTE_Rebind(Struct_Drive_RTE *RTE, uint32_t Now)
{
    const uint32_t Cause = RTE->Drive.First_Cause, Evt = RTE->Drive.First_Evt;
    Drive_State_Init(&RTE->Drive, RTE->Drive.Inst, Param_Active_Get(RTE));
    RTE->Drive.First_Cause = Cause;
    RTE->Drive.First_Evt = Evt;
    RTE->is_Acquired = RTE->is_Spd_Due = false;
    RTE->Cnt = 0;
    RTE->Start_Time = Now;
}

/**
 * @brief 核对帧内 ADC 证据、母线读数以及各相身份和测量值。
 *
 * @param[in]  State  本实例的整机运行与故障状态
 * @param[in]  In     本拍整机输入快照
 *
 * @return 所需反馈完整且符合当前绑定时为 true。
 */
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

/** @brief 置软件禁止并撤销复位低电平记录，沿用模式时标锁存故障。 */
void Drive_RTE_Inhibit(Struct_Drive_RTE *RTE, Struct_Drive_Out *Out, uint32_t Cause, uint32_t Evt)
{
    if (!RTE || !Out) return;
    if (RTE->Param_Calib.e_Status == PE_READY) {
        RTE->Param_Calib.Reason = PE_TUNE_FAULT;
        RTE->Param_Calib.e_Status = PE_DENIED;
    }
    RTE->PWM.is_Inhibit_Cmd = true;
    RTE->Drive.Drive_Cmd_Edge.is_Low_Rst = false;
    /* 撤权接口只有事件号，沿用原时标。入口早退和出口跳闸都在本次返回前复位。 */
    Drive_Flt_Latch(&RTE->Drive, Cause, Evt, RTE->Drive.Entered_Time);
    Out->Flt |= RTE->Drive.Flt_Latched;
    Out->e_Mode = PE_FAILURE;
    Out->is_Waiting = false;
}

/** @brief 控制中断独占换版，先提交活动区和使用许可，最后发布采用事件的回执。 */
static void Param_Publish(Struct_Drive_RTE *RTE, uint32_t Evt)
{
    const uint16_t Next = RTE->Param_Bank.Active_Idx ^ 1U;
    RTE->Drive.Param.Ver = RTE->Param_Bank.Param[Next].Ver;
    RTE->Param_Bank.Active_Idx = Next;
    RTE->Param_Calib.Applied_Evt = Evt;
    RTE->Param_Calib.Reason = PE_TUNE_OK;
    RTE->Param_Calib.e_Status = PE_APPLIED;
}

/** @brief 正常控制结果和最终许可已确定，等待不推进任务，拒绝不回写历史积分。 */
void Param_Calib_PI_Apply(Struct_Drive_RTE *RTE, const Struct_Drive_Out *Out)
{
    Struct_Param_Calib_State *Cal = &RTE->Param_Calib;
    if (Cal->e_Status != PE_READY || Cal->Req.e_Action != PE_PI_TUNE) return;
    const uint16_t Mask = Cal->Req.Field_Mask;
    const uint16_t Axes = (Mask | (Mask >> 4)) & PE_TUNE_CUR_KP;
    const bool Spd = (Mask & PE_TUNE_SPD) != 0;
    if (Out->Flt || RTE->Drive.Flt_Latched) Cal->Reason = PE_TUNE_FAULT;
    else if (Cal->Cancel) Cal->Reason = PE_TUNE_CANCELLED;
    /* 速度首发前有正常的等待拍，此时尚无电流调节和 PWM 许可。 */
    else if (RTE->Drive.e_Mode != PE_RUN) Cal->Reason = PE_TUNE_STOPPED;
    else if (Out->is_Waiting) {
        Cal->Reason = PE_TUNE_WAIT_SPD;
        return;
    } else if (RTE->PWM.is_Inhibit_Cmd || !Out->is_Cur_Ctrl_Called) Cal->Reason = PE_TUNE_STOPPED;
    else if (Spd && !Out->is_Spd_Ctrl_Called) {
        Cal->Reason = PE_TUNE_WAIT_SPD;
        return;
    } else if ((Axes && (Out->PWM_Mod.Span_Lim_Mask || (Out->Cur_Reg.PI_Lim_Mask & Axes))) ||
               (Spd && Out->is_Spd_PI_Limited)) {
        Cal->Reason = PE_TUNE_WAIT_LIMIT;
        return;
    } else if (!PI_State_Migrate(&RTE->Drive.Ctrl, Out, &Cal->Delta_Kp, Cal->Delta_Spd_Kp)) {
        Cal->Reason = PE_TUNE_MIGRATE_FAIL;
    } else {
        Param_Publish(RTE, RTE->Evt);
        return;
    }
    Cal->e_Status = PE_DENIED;
}

/**
 * @brief 在帧准入期间决定是否采用就绪参数。
 *
 * @param[in,out]  RTE       当前实例的调度、参数与控制状态
 * @param[in]      In        本拍整机输入快照
 * @param[in]      Flt       本拍已有的故障位掩码
 * @param[in,out]  Ver       本拍输入版本，采用候选时更新
 * @param[in]      is_Board  是否按本地原码路径处理
 *
 * @pre 候选已经发布为 PE_READY，调用时尚未推进本拍速度分频。
 * @post 在线斜率仅在速度任务到期时生效。未到期且资格有效时保留候选，拒绝时保留活动版。
 */
static void Param_Calib_Apply(Struct_Drive_RTE *RTE, const Struct_Drive_In *In, uint32_t Flt, uint32_t *Ver,
                              bool is_Board)
{
    Struct_Param_Calib_State *Param_Calib_State = &RTE->Param_Calib;
    const Struct_Drive_Cfg *Cfg = &Param_Active_Get(RTE)->Cfg;
    const Struct_Drive_Cmd *Drive_Cmd = &In->Drive_Cmd;
    const Struct_Common_Flt_Cfg *Flt_Cfg = &Cfg->Common_Flt;
    const bool is_Online = Param_Calib_State->Req.e_Action == PE_SPEED_RATE;
    const bool is_PI = Param_Calib_State->Req.e_Action == PE_PI_TUNE;
    /* 标定不改保护和时基。服务及入口跳闸已在 Flt 中。 */
    if (Flt || RTE->Drive.Flt_Latched || !Drive_Cmd->is_Valid || !Drive_Cmd->Owner ||
        (!is_Board && In->Now - Drive_Cmd->Time >= Cfg->Cmd_Time)) goto denied;
    if (is_Online || is_PI) {
        if (RTE->Drive.e_Mode != PE_RUN || RTE->Drive.Entered_Time != Param_Calib_State->Run_Time ||
            RTE->Drive.Owner != Param_Calib_State->Owner || RTE->Drive.e_Src != Param_Calib_State->e_Src ||
            Drive_Cmd->e_Src != RTE->Drive.e_Src ||
            Drive_Cmd->Owner != RTE->Drive.Owner || !Drive_Cmd->is_Enb || Drive_Cmd->is_Rst ||
            (!is_Board && (!isfinite(Drive_Cmd->Target) || !In_Range(0, Drive_Cmd->Trq_Lim)))) goto denied;
    } else if (RTE->Drive.e_Mode != PE_STANDBY || !In->is_PWM_Inhibited || Drive_Cmd->is_Enb) goto denied;
    if (RTE->is_Acquired && !Fbk_Frame_Valid(&RTE->Drive, In)) goto denied;
    for (int i = 0; i < 6; ++i)
        if (fabsf(In->Cur_Phs_Meas.X[i]) >= Cfg->Release) goto denied;
    /* 只比较母线阈值，不推进保护计时。 */
    for (int j = 0; j < 2; ++j)
        if (In->Dc_Bus_Volt_Meas[j] <= Flt_Cfg->Dc_Bus_Under_Volt ||
            In->Dc_Bus_Volt_Meas[j] >= Flt_Cfg->Dc_Bus_Over_Volt) goto denied;
    /* 只在速度任务本来就要执行时采用新斜率。沿用拍初斜坡和积分，不补调。 */
    if (is_Online && RTE->Cnt != Cfg->Spd_Phase) return;
    if (is_PI) return; /* 当拍误差和出口跳闸尚不可用。 */
    Param_Publish(RTE, In->Evt);
    *Ver = RTE->Drive.Param.Ver;
    return;
denied:
    Param_Calib_State->Reason = Flt || RTE->Drive.Flt_Latched ? PE_TUNE_FAULT : PE_TUNE_STOPPED;
    Param_Calib_State->e_Status = PE_DENIED;
}

/* 准入只产生两项可能覆盖原帧的值。保留来帧的错误版本，不能用活动版本掩盖它。 */
typedef struct {
    uint32_t Ver;
    bool is_Rst_Authorized;
} Struct_Frame_Stamp;

static const Struct_Drive_Out Empty_Out = {0};

/**
 * @brief 判定本事件能否进入控制计算并产生准入信息。
 *
 * @param[in,out]  RTE     当前实例的调度、参数与控制状态
 * @param[in]      In      本拍整机输入快照
 * @param[in]      Window  本拍装载标识、时钟域、通道可用性和入口故障
 * @param[out]     Out     本拍模式、控制结果、执行请求与故障记录
 * @param[out]     Stamp   本拍准入确定的参数版本与复位授权
 * @param[in]      e_Path  本地采集、外部快照或独立单元的调用来源
 *
 * @retval PE_OK         事件已准入，可以继续执行应用层控制。
 * @retval PE_WAIT       等待首帧条件，或首帧前复位成功后重新等待。
 * @retval PE_DUPLICATE  与上一次准入的事件号相同，未重复执行控制。
 * @retval PE_REJECTED   首帧故障或执行窗口不合格。
 *
 * @pre 输入帧和执行窗口在本次同步调用期间保持有效。
 * @post 仅 PE_OK 写入 Stamp 并推进事件号、样本号和速度分频。
 * @note 重复事件先清本次输出，再检查入口故障。无故障时直接返回，
 *       有故障时先拒绝就绪候选并撤权。新事件在检查执行窗口前先置软件禁止。
 */
static Enum_Status Frame_Admission_Step(Struct_Drive_RTE *RTE, const Struct_Drive_In *In,
                                        const Struct_Window_State *Window, Struct_Drive_Out *Out,
                                        Struct_Frame_Stamp *Stamp, Enum_Mtr_Path e_Path)
{
    const Struct_Drive_Param *Active = Param_Active_Get(RTE);
    const Struct_Drive_Cfg *Cfg = &Active->Cfg;
    uint32_t Flt = In->Trip_Bridge_Mask ? PE_F_TRIP : 0;
    const bool is_Board = e_Path == PE_PATH_ACTIVE && In->e_Cmd_Input != PE_INPUT_OTHER;
    if (is_Board && In->e_Cmd_Input == PE_INPUT_CAN && In->is_Heartbeat_Lost && !Cfg->Common_Flt.is_F16_Masked)
        Flt |= PE_F_LINK;
    if (e_Path == PE_PATH_FRAME) {
        if (In->Inst != RTE->Drive.Inst || In->Ver != Active->Ver)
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
        Out->is_Spd_PI_Limited = false;
        Out->is_Spd_Ctrl_Called = Out->is_Cur_Ctrl_Called = Out->is_Waiting = Out->is_Ctrl_Limited = false;
    } else {
        *Out = Empty_Out;
    }
    /* 只把本拍输入的故障交给 ASW，外部窗口原因仍按原顺序锁存。 */
    Out->Flt = Flt;
    Flt |= Window->Flt;
    if (is_Duplicate) {
        if (Flt) {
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
    if (RTE->Param_Calib.e_Status == PE_READY) {
        Param_Calib_Apply(RTE, In, Flt, &Stamp->Ver, is_Board);
        Cfg = &Param_Active_Get(RTE)->Cfg;
    }
    RTE->is_Acquired = true;
    Stamp->is_Rst_Authorized = !Flt && In->is_Rst_Authorized;
    RTE->Drive.Flt_Latched |= Flt;
    RTE->is_Spd_Due = RTE->Cnt == Cfg->Spd_Phase;
    RTE->Cnt = RTE->Cnt + 1U == Cfg->Spd_Div ? 0 : (uint16_t)(RTE->Cnt + 1U);
    ++RTE->Calls;
    return PE_OK;
}

/**
 * @brief 复制原始快照，仅覆盖准入给出的版本和复位授权。
 *
 * @param[out]  Prepared  供本拍应用层使用的独立输入快照
 * @param[in]   In        本拍整机输入快照
 * @param[in]   Stamp     本拍准入确定的参数版本与复位授权
 */
static void Frame_Prepare(Struct_Drive_In *Prepared, const Struct_Drive_In *In,
                          const Struct_Frame_Stamp *Stamp)
{
    *Prepared = *In;
    Prepared->Ver = Stamp->Ver;
    Prepared->is_Rst_Authorized = Stamp->is_Rst_Authorized;
}

/** @brief 先查分阶段调用的存储区，再仅为准入成功的事件生成独立快照。 */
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

/** @brief 沿用准入阶段的默认禁止，仅在六通道齐备且请求获准时量化 PWM。 */
static Enum_Status PWM_Prepare_Finish(Struct_Drive_RTE *RTE, const Struct_Window_State *Window,
                                      Struct_Drive_Out *Out, Enum_Status e_Status)
{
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

/**
 * @brief 使用修正了版本或复位授权的私有快照调用整机控制。
 *
 * 仅切版或撤销复位授权时生成私有帧。正常拍不分配副本。
 *
 * @param[in,out]  RTE     当前实例的调度、参数与控制状态
 * @param[in]      In      本拍整机输入快照
 * @param[in,out]  Out     本拍模式、控制结果、执行请求与故障记录
 * @param[in]      Stamp   本拍准入确定的参数版本与复位授权
 * @param[in]      e_Path  本地采集、外部快照或独立单元的调用来源
 *
 * @return 已准入的应用层调用状态。
 */
static Enum_Status RTE_Adjusted_Step(Struct_Drive_RTE *RTE, const Struct_Drive_In *In,
                                     Struct_Drive_Out *Out, const Struct_Frame_Stamp *Stamp,
                                     Enum_Mtr_Path e_Path)
{
    Struct_Drive_In Adjusted_In;
    Frame_Prepare(&Adjusted_In, In, Stamp);
    return Drive_Ctrl_Active_Step(&RTE->Drive, Param_Active_Get(RTE), &Adjusted_In, RTE->is_Spd_Due, Out, e_Path);
}

/** @brief 直接借用原快照，只有版本或复位授权改变时才构造本拍副本。 */
Enum_Status RTE_Path_Step(Struct_Drive_RTE *RTE, const Struct_Drive_In *In,
                          const Struct_Window_State *Window, Struct_Drive_Out *Out, Enum_Mtr_Path e_Path)
{
    Struct_Frame_Stamp Stamp;
    const Enum_Status e_Ready = Frame_Admission_Step(RTE, In, Window, Out, &Stamp, e_Path);
    if (e_Ready != PE_OK) return e_Ready;
    const Enum_Status e_Status = Stamp.Ver != In->Ver || Stamp.is_Rst_Authorized != In->is_Rst_Authorized ?
        RTE_Adjusted_Step(RTE, In, Out, &Stamp, e_Path) :
        Drive_Ctrl_Active_Step(&RTE->Drive, Param_Active_Get(RTE), In, RTE->is_Spd_Due, Out, e_Path);
    return PWM_Prepare_Finish(RTE, Window, Out, e_Status);
}

/** @brief 检查外部快照入口的实例与指针，按 PE_PATH_FRAME 调用共用调度。 */
Enum_Status Drive_RTE_Step(Struct_Drive_RTE *RTE, const Struct_Drive_In *In,
                           const Struct_Window_State *Window, Struct_Drive_Out *Out)
{
    if (!RTE || !RTE->is_Init || !In || !Window || !Out) {
        if (Out) *Out = Empty_Out;
        if (RTE && RTE->is_Init) RTE->PWM.is_Inhibit_Cmd = true;
        return PE_INVALID;
    }
    const Enum_Status Result = RTE_Path_Step(RTE, In, Window, Out, PE_PATH_FRAME);
    if (Result == PE_OK) Param_Calib_PI_Apply(RTE, Out);
    return Result;
}

/** @brief 独立分阶段入口以软件许可为最终出口。板级路径另等出口 OST 复核。 */
Enum_Status Drive_RTE_Finish(Struct_Drive_RTE *RTE, const Struct_Drive_In *Prepared,
                             const Struct_Window_State *Window, Struct_Drive_Out *Out,
                             Enum_Status e_Status)
{
    (void)Prepared;
    const Enum_Status Result = PWM_Prepare_Finish(RTE, Window, Out, e_Status);
    if (Result == PE_OK) Param_Calib_PI_Apply(RTE, Out);
    return Result;
}
