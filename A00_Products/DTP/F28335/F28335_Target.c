/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file F28335_Target.c
 * @brief F28335 原始采集、ADC 校零和整机 PWM 调度。
 */

#include "F28335_Target.h"
#include "Drive_RTE_Internal.h"
#include "Drive_Ctrl_Internal.h"
#include <math.h>
#include <stddef.h>

/* 离线配置。窗口和容差需用已确认无流的板卡重新核验。 */
#define ZERO_NOMINAL_V 1.65f
#define ZERO_BAND_V 0.050f
#define ZERO_SPAN_V 0.010f
#define ZERO_STILL_CODES 2
#define ZERO_INV_SAMPLES (1.0f / PE_ZERO_SAMPLES)

/** @brief 声明冷建和停机重配共用的校零复位入口。 */
static void ADC_Zero_Rst(Struct_F28335_Target *Target);

/** @brief 在计算周期计数前检查范围，绑定 ADC 初始版并建立 PWM 计数边界。 */
Enum_Status F28335_Target_Init(Struct_F28335_Target *Target, const Struct_Drive_Cfg *Cfg)
{
    if (!Target) return PE_INVALID;
    Target->is_Busy = false;
    Target->Entries = Target->Completed = Target->Reentries = 0;
    Target->TBPRD = 0;
#if PE_CCS_TUNE
    Target->Param_Tune = (Struct_Param_Tune){0};
#endif
    Target->Out = (Struct_Drive_Out){0};
    Target->e_Status = PE_INVALID;
    Target->In = (Struct_Drive_In){0};
    static const Struct_DTP_Com Empty_Com = {0};
    Target->Com = Empty_Com;
    Target->Drive_Cmd_Ovrd = (Struct_Drive_Cmd_Ovrd){0}; /* 选 CAN，本地禁用、无复位，转矩模式，两给定为零 */
    Target->Nominal_Time = Target->Samples = 0;
    Target->ADC_Misses = Target->SPI_Err = 0;
    static const Struct_Target_ADC Empty_ADC = {.is_Recorded = false};
    Target->ADC = Empty_ADC;
    const Struct_ADC_Cfg Auto = {PE_ADC_AUTO, PE_ADC_AUTO, 0, 1};
    ADC_Prepare(&Auto, 1, &Target->ADC.Active);
    Target->is_Clk_Started = false;
    ADC_Zero_Rst(Target);
    Target->RDC = (Struct_RDC_Diag){0};
    Target->Trip_Phs_Mask = 0;
    /* 先检查计数器范围，再乘。上下计数每周期走两段 TBPRD。 */
    if (!Cfg || Cfg->PWM_Period > 2UL * UINT16_MAX / PE_SYSCLK_MHZ) {
        Drive_RTE_PWM_Init(&Target->RTE, NULL, 1, 0, 1, 0, true);
        return PE_INVALID;
    }
    Struct_Drive_Cfg Board = *Cfg;
    if (!Board.Startup_Timeout) Board.Startup_Timeout = PE_STARTUP_LIMIT_US;
    const uint16_t Top = (uint16_t)(Board.PWM_Period * PE_SYSCLK_MHZ / 2UL);
    if (Drive_RTE_PWM_Init(&Target->RTE, &Board, 1, 0, 1, Top, true) != PE_OK) return PE_INVALID;
#if PE_CCS_TUNE
    const Struct_Drive_Param *Active = Param_Active_Get(&Target->RTE);
    Target->Param_Tune.Req.Edit = (Struct_Param_Tune_Value){
        Active->Cfg.Kp, Active->Cfg.Ki, Active->Cfg.Spd_Kp, Active->Cfg.Spd_Ki,
        Active->Cfg.Spd_Rate, Active->Mtr.Rs
    };
    Target->Param_Tune.Req.Base_Ver = Target->Param_Tune.Ack.Active_Ver = Active->Ver;
#endif
    Target->TBPRD = Top;
    Target->e_Status = PE_WAIT;
    return PE_OK;
}

/** @brief 按 ABCUVW 归并六相跳闸位，结果位 0 和位 1 分别对应 ABC 和 UVW 桥。 */
static uint16_t Trip_Phs_To_Bridge_Mask(uint16_t Trip_Phs_Mask)
{
    return (uint16_t)(((Trip_Phs_Mask & 7U) ? 1U : 0U) | ((Trip_Phs_Mask & 56U) ? 2U : 0U));
}

/* 顺序只在这里定义。动作有效区沿用原板级判据，恢复窗为离线示例。 */
const Struct_ADC_Board F28335_ADC_Board = {
    {1, 0, 4, 2, 3, 5, 7, 8, 6, 9}, {0.6f, 2.8f}, {0.65f, 2.75f}
};

/**
 * @brief 清空校零进度与候选，将八路工作零偏恢复为名义中点电压。
 *
 * @param[in,out]  Target  本实例的板级采集、通信与控制上下文
 */
static void ADC_Zero_Rst(Struct_F28335_Target *Target)
{
    static const Struct_ADC_Zero Initial = {0};
    Target->Zero = Initial;
    for (int i = 0; i < 8; ++i) Target->Zero.Offs[i] = ZERO_NOMINAL_V;
    Target->Dc_Cur_Valid_Mask = 0;
    Target->Dc_Cur[0] = Target->Dc_Cur[1] = 0;
}

/** @brief 先在局部构建下一版，成功后切换工作组并重新建立首帧资格。 */
Enum_Status F28335_ADC_Cfg_Apply(Struct_F28335_Target *Target, const Struct_ADC_Cfg *Cfg, uint32_t Base,
                                 uint32_t Now, bool is_Triggers_Stopped, bool is_PWM_Inhibited)
{
    if (!Target || !Cfg || !Target->RTE.is_Init) return PE_INVALID;
    Struct_Drive_RTE *RTE = &Target->RTE;
    const bool is_Startup = !Target->Entries && RTE->Drive.e_Mode == PE_SLEEP;
    if (!is_Triggers_Stopped || !is_PWM_Inhibited || Target->is_Busy || !RTE->PWM.is_Inhibit_Cmd ||
        (!is_Startup && (RTE->Drive.e_Mode != PE_STANDBY ||
            !Target->In.is_PWM_Inhibited || Target->In.Drive_Cmd.is_Enb)) ||
        Target->Trip_Phs_Mask || RTE->Drive.Flt_Latched ||
        RTE->Param_Calib.e_Status == PE_QUEUED || RTE->Param_Calib.e_Status == PE_READY ||
        Base != Target->ADC.Active.Ver || Base == UINT32_MAX) return PE_REJECTED;
    Struct_ADC_Setup Next;
    if (!ADC_Prepare(Cfg, Base+1U, &Next)) return PE_INVALID;
    /* 停触发后独占重建，保留控制参数、事件计数和首因。 */
    Drive_RTE_Rebind(RTE, Now);
    RTE->Drive.ADC_Ver = Next.Ver;
    Target->ADC.Active = Next;
    Target->ADC.Frame = (Struct_ADC_Data){0};
    const Enum_Cmd_Input Input = Target->In.e_Cmd_Input;
    const Struct_Drive_Cmd Held = Target->In.Drive_Cmd;
    Target->In = (Struct_Drive_In){0};
    if (Input != PE_INPUT_OTHER && Held.is_Valid && !Held.is_Enb) {
        Target->In.e_Cmd_Input = Input;
        Target->In.Drive_Cmd = Held;
    }
    Target->Out = (Struct_Drive_Out){0};
    Target->RDC.is_History = false;
    Target->is_Clk_Started = false;
    ADC_Zero_Rst(Target);
    Target->e_Status = PE_WAIT;
    return PE_OK;
}

/**
 * @brief 将 ADC 原码映射为电流、母线电压及同帧质量证据。
 *
 * @param[in,out]  Target  本实例的板级采集、通信与控制上下文
 * @param[in]      Raw     板级原码帧及采集状态
 *
 * @post 缺帧时清本拍样本号、原码区和有效掩码，直流电流值可能仍为旧值，须查有效位。
 *       首次通道异常同时冻结质量和数据，后续采集只更新当前帧。
 */
static void ADC_Frame_Convert(Struct_F28335_Target *Target, const Struct_F28335_Raw *Raw)
{
    Struct_Drive_In *In = &Target->In;
    Struct_ADC_Quality *ADC_Quality = &In->ADC;
    Struct_ADC_Data *Frame = &Target->ADC.Frame;
    ADC_Quality->Inst = In->Inst;
    ADC_Quality->Evt = In->Evt;
    ADC_Quality->Ver = Target->ADC.Active.Ver;
    ADC_Quality->is_Offs_Ready = Target->Zero.is_Ready;
    if (!Target->RTE.is_Acquired) Target->RTE.Drive.ADC_Ver = ADC_Quality->Ver;
    ADC_Quality->Sat_Mask = ADC_Quality->Low_Mask = ADC_Quality->High_Mask = ADC_Quality->Failed_Mask = ADC_Quality->Recovery_Mask = 0;
    ADC_Quality->Bus_Sat_Mask = ADC_Quality->Bus_Failed_Mask = ADC_Quality->Reason = 0;
    In->is_Present = Raw->is_ADC_Ready;
    if (!Raw->is_ADC_Ready) {
        Target->Dc_Cur_Valid_Mask = 0;
        In->Cur_Phs_Valid_Mask = In->Dc_Bus_Volt_Valid_Mask = ADC_Quality->Received_Mask = 0;
        In->Sample = ADC_Quality->Sample = ADC_Quality->Time = 0;
        for (unsigned i = 0; i < 6; ++i) {
            In->Identity[i] = 0;
            In->Cur_Phs_Meas.X[i] = 0;
        }
        In->Dc_Bus_Volt_Meas[0] = In->Dc_Bus_Volt_Meas[1] = 0;
        static const Struct_ADC_Data Empty = {0};
        *Frame = Empty;
        ADC_Quality->Reason = PE_ADC_MISSING;
        ++Target->ADC_Misses;
    } else {
        ADC_Quality->Sample = In->Sample = ++Target->Samples;
        ADC_Quality->Time = In->Time.Sample_Time[0];
        for (unsigned i = 0; i < 12; ++i) Frame->Raw[i] = Raw->ADC[i];
        const uint16_t Mask = ADC_Decode(&F28335_ADC_Board, &Target->ADC.Active, Frame, ADC_Quality);
        In->Cur_Phs_Valid_Mask = Mask & 63U;
        Target->Dc_Cur_Valid_Mask = Mask >> 6;
        In->Dc_Bus_Volt_Valid_Mask = (uint16_t)(3U & ~ADC_Quality->Bus_Failed_Mask);
        for (unsigned i = 0; i < 6; ++i) {
            In->Identity[i] = (uint16_t)i;
            In->Cur_Phs_Meas.X[i] = (Mask & (1U << i)) ?
                (Frame->Volt[i] - Target->Zero.Offs[i])*24.99f : 0;
        }
        for (unsigned j = 0; j < 2; ++j) {
            In->Dc_Bus_Volt_Meas[j] = (In->Dc_Bus_Volt_Valid_Mask & (1U << j)) ? Frame->Volt[8U+j]*99.920457f : 0;
            if (Target->Dc_Cur_Valid_Mask & (1U << j))
                Target->Dc_Cur[j] = (Frame->Volt[6U+j] - Target->Zero.Offs[6U+j])*24.99f;
        }
    }
    /* 首次异常同时冻结全部通道。没有 ADC 帧时只留事件，不沿用旧原码或系数。 */
    if (!Target->ADC.is_Recorded && (In->Dc_Bus_Volt_Valid_Mask != 3U || In->Cur_Phs_Valid_Mask != 63U ||
                             Target->Dc_Cur_Valid_Mask != 3U)) {
        Target->ADC.First = *ADC_Quality;
        Target->ADC.First_Data = *Frame;
        Target->ADC.is_Recorded = true;
    }
}

/**
 * @brief 计算从机械码 B 到 A 的最短有向步进。
 *
 * 半圈歧义由步进限值否决。
 *
 * @param[in]  A  当前机械位置码
 * @param[in]  B  参考机械位置码
 *
 * @return 有符号码差，范围为 -2048 至 2047 码。
 */
static int16_t RDC_Code_Delta(uint16_t A, uint16_t B)
{
    return (int16_t)((A + 6144U - B) & 4095U) - 2048;
}

/**
 * @brief 检查旋变帧状态、故障字和位置步进并更新机械角。
 *
 * @param[in,out]  Target  本实例的板级采集、通信与控制上下文
 * @param[in]      Raw     板级原码帧及采集状态
 *
 * @retval 0            位置样本有效。
 * @retval PE_F_MOTION  旋变通信、设备故障或位置步进异常。
 *
 * @post 失败时本拍位置无效，更新最近失败证据并中断步进比较。下次合格位置重新建立基准。
 *       成功时清连续失败次数，保留累计次数、锁存位和最近失败记录。
 */
static uint32_t RDC_Step(Struct_F28335_Target *Target, const Struct_F28335_Raw *Raw)
{
    Struct_RDC_Diag *RDC_Diag = &Target->RDC;
    const uint16_t Code = Raw->Pos_Word >> 4;
    RDC_Diag->Flt = 0;
    RDC_Diag->Delta = 0;
    if (Raw->e_Pos_Status != PE_RDC_OK) {
        ++Target->SPI_Err;
        RDC_Diag->Flt |= Raw->e_Pos_Status == PE_RDC_STALE ? PE_RDC_OLD :
                    Raw->e_Pos_Status == PE_RDC_TIMEOUT ? PE_RDC_LATE : PE_RDC_OVERFLOW;
    } else if (Raw->RDC_Flt) {
        RDC_Diag->Flt |= Raw->RDC_Flt;
        for (int i = 0; i < 8; ++i)
            if (Raw->RDC_Flt & (1U << i)) ++RDC_Diag->Device_Cnt[i];
    } else if (RDC_Diag->is_History) {
        RDC_Diag->Delta = RDC_Code_Delta(Code, RDC_Diag->Last_Good);
        if (fabsf((float)RDC_Diag->Delta * (PE_TAU_F / 4096.0f)) > Param_Active_Get(&Target->RTE)->Cfg.Theta_Mech_Step_Max)
            RDC_Diag->Flt |= PE_RDC_JUMP;
    }
    if (RDC_Diag->Flt) {
        RDC_Diag->Latched |= RDC_Diag->Flt;
        ++RDC_Diag->Failed;
        ++RDC_Diag->Consecutive;
        RDC_Diag->Bad_Word = Raw->Pos_Word;
        RDC_Diag->Bad_Reason = RDC_Diag->Flt;
        RDC_Diag->Bad_Delta = RDC_Diag->Delta;
        RDC_Diag->Bad_Evt = Target->In.Evt;
        RDC_Diag->Bad_Time = Raw->IRQ_Time;
        RDC_Diag->is_History = false;
        Target->In.is_Pos_Valid = false;
        Target->In.Theta_Mech = 0;
        return PE_F_MOTION;
    }
    RDC_Diag->Last_Good = Code;
    RDC_Diag->is_History = true;
    RDC_Diag->Consecutive = 0;
    const uint16_t Mech_Code = (uint16_t)((Code + 4096U - 4025U) & 4095U);
    Target->In.Theta_Mech = (float)Mech_Code * (PE_TAU_F / 4096.0f);
    Target->In.is_Pos_Valid = true;
    return 0;
}

/**
 * @brief 在校零阶段累计八路偏差，完成后暂存候选零点。
 *
 * @param[in,out]  Target  本实例的板级采集、通信与控制上下文
 * @param[in]      Flt     本拍已有的故障位掩码
 *
 * @retval 0            本拍未报告校零故障，进度见校零状态。
 * @retval PE_F_CONFIG  校零失败。
 *
 * @post 集满 PE_ZERO_SAMPLES 个样本只置候选就绪。出口复核通过后才替换工作零点，下一拍使用。
 * @see F28335_Target_Finish
 */
static uint32_t ADC_Zero_Step(Struct_F28335_Target *Target, uint32_t Flt)
{
    Struct_ADC_Zero *Zero = &Target->Zero;
    Struct_Drive_In *In = &Target->In;
    const Struct_Drive_State *State = &Target->RTE.Drive;
    const uint32_t Age = In->Now - State->Entered_Time;
    const bool is_Done = In->Cur_Phs_Valid_Mask == 63 && In->Dc_Bus_Volt_Valid_Mask == 3 &&
                          Target->Dc_Cur_Valid_Mask == 3;
    const bool is_Safe = In->is_PWM_Inhibited && !In->Trip_Bridge_Mask && !State->Flt_Latched && !Flt;
    In->is_Self_Test_OK = is_Done && is_Safe && (State->e_Mode == PE_INIT ? Age >= PE_ZERO_SETTLE_US :
                                             State->e_Mode != PE_SLEEP);
    In->is_Offs_OK = Zero->is_Ready && In->is_Self_Test_OK;
    if (Zero->is_Ready || State->e_Mode != PE_ADC_CALIB) return 0;
    if (Age >= Param_Active_Get(&Target->RTE)->Cfg.Startup_Timeout) Zero->Reason |= PE_ZERO_EXPIRED;
    if (!is_Safe || Zero->is_Pending) Zero->Reason |= PE_ZERO_INTERRUPTED;
    if (!is_Done || Flt) {
        Zero->Bad_Ch_Mask = (uint16_t)(0xffU & ~(In->Cur_Phs_Valid_Mask | (Target->Dc_Cur_Valid_Mask << 6)));
        Zero->Reason |= PE_ZERO_INPUT;
    }
    if (Zero->Reason) return PE_F_CONFIG;

    if (!Zero->Cnt) Zero->Anchor = Target->RDC.Last_Good;
    const int16_t Move = RDC_Code_Delta(Target->RDC.Last_Good, Zero->Anchor);
    if (Move < -ZERO_STILL_CODES || Move > ZERO_STILL_CODES) Zero->Reason |= PE_ZERO_MOVING;
    for (int i = 0; i < 8; ++i) {
        const float V = Target->ADC.Frame.Volt[i];
        if (!Zero->Cnt || V < Zero->Low[i]) Zero->Low[i] = V;
        if (!Zero->Cnt || V > Zero->High[i]) Zero->High[i] = V;
        uint16_t Reason = 0;
        if (fabsf(V - ZERO_NOMINAL_V) > ZERO_BAND_V) Reason |= PE_ZERO_RANGE;
        if (Zero->High[i] - Zero->Low[i] > ZERO_SPAN_V) Reason |= PE_ZERO_SPREAD;
        if (Reason) {
            Zero->Bad_Ch_Mask |= (uint16_t)(1U << i);
            Zero->Reason |= Reason;
        }
    }
    if (Zero->Reason) return PE_F_CONFIG;
    /* 累计相对名义中点的差，减少单精度累加误差。最后一拍仍用原工作组。 */
    for (int i = 0; i < 8; ++i) Zero->Sum_Delta[i] += Target->ADC.Frame.Volt[i] - ZERO_NOMINAL_V;
    if (++Zero->Cnt == PE_ZERO_SAMPLES) {
        for (int i = 0; i < 8; ++i)
            Zero->Cand[i] = ZERO_NOMINAL_V + Zero->Sum_Delta[i]*ZERO_INV_SAMPLES;
        Zero->is_Pending = true;
    }
    return 0;
}

/**
 * @brief 对齐名义时标，合并原始测量、命令及采集故障。
 *
 * @param[in,out]  Target      本实例的板级采集、通信与控制上下文
 * @param[in]      Raw         板级原码帧及采集状态
 * @param[in]      Evt         本拍控制事件号
 * @param[in]      Simulation  主机注入命令，板级路径传 NULL
 *
 * @return 交给本拍调度的故障位掩码。
 *
 * @note 首次用 IRQ_Time 锚定名义时标，随后按 PWM 周期递推。通信时效和旋变错误记录仍用实际中断时标。
 */
static uint32_t F28335_Sample_Step(Struct_F28335_Target *Target, const Struct_F28335_Raw *Raw,
                                   uint32_t Evt, const Struct_Drive_Cmd *Simulation)
{
    const Struct_Drive_Cfg *Cfg = &Param_Active_Get(&Target->RTE)->Cfg;
    const uint32_t Period = Cfg->PWM_Period;
    /* 首拍定基，后续按载波名义周期推进。 */
    if (Target->is_Clk_Started) {
        Target->Nominal_Time += Period;
    } else {
        Target->is_Clk_Started = true;
        Target->Nominal_Time = Raw->IRQ_Time;
    }
    const uint32_t Now = Target->Nominal_Time;
    Struct_Drive_In *In = &Target->In;
    In->Now = Now;
    In->Time.Clk = Target->RTE.Clk;
    In->Time.Pos_Time = Now;
    In->Time.Sample_Time[0] = In->Time.Sample_Time[1] = Now - Period/2U;
    In->Time.Load_Time = Now + Period;
    In->Time.Load_ID = Evt + 1U;
    In->Time.Center_Time[0] = In->Time.Center_Time[1] = In->Time.Load_Time + Period/2U;
    In->is_PWM_Inhibited = Raw->is_PWM_Inhibited;
    In->is_Service_Released = true;
    In->is_Rst_Authorized = false;
    Target->Trip_Phs_Mask |= Raw->Trip_Phs_Mask;
    In->Trip_Bridge_Mask = Trip_Phs_To_Bridge_Mask(Target->Trip_Phs_Mask);
    ADC_Frame_Convert(Target, Raw);
    const uint32_t Flt = RDC_Step(Target, Raw);
    const uint32_t Zero_Flt = ADC_Zero_Step(Target, Flt);
#if defined(PE_VIRTUAL_IO)
    if (Simulation) {
        if (In->e_Cmd_Input != PE_INPUT_OTHER)
            Target->RTE.Drive.Drive_Cmd_Edge = (Struct_Drive_Cmd_Edge){0};
        In->e_Cmd_Input = PE_INPUT_OTHER;
        In->is_Drive_Cmd_New = In->is_Heartbeat_Lost = false;
        In->Drive_Cmd = (Struct_Drive_Cmd){.Owner=1, .is_Valid=true, .Sequence=Evt, .Time=Now,
            .Trq_Lim=Cfg->Cur_Cmd_Cfg.Trq_Lim, .e_Src=Simulation->e_Src,
            .Target=Simulation->Target, .is_Enb=Simulation->is_Enb};
        return Flt | Zero_Flt;
    }
#else
    (void)Simulation;
#endif
    const Enum_Cmd_Input Previous = In->e_Cmd_Input;
    DTP_Com_Take(&Target->Com, &Target->Drive_Cmd_Ovrd, In, Raw, Cfg);
    if (Previous != In->e_Cmd_Input) Target->RTE.Drive.Drive_Cmd_Edge = (Struct_Drive_Cmd_Edge){0};
    return Flt | Zero_Flt;
}

/**
 * @brief 按输入来源构造本拍快照并独占目标实例。
 *
 * @param[in,out]  Target      本实例的板级采集、通信与控制上下文
 * @param[in]      Now         工程量路径使用的当前时刻，μs
 * @param[in]      Frame       外部工程量快照，NULL 表示缺帧
 * @param[in]      Raw         板级采集帧，NULL 时改用工程量快照
 * @param[in]      Simulation  主机注入命令，板级路径传 NULL
 *
 * @retval PE_OK         本拍控制调用已完成，输出许可另查本拍状态。
 * @retval PE_WAIT       等待首帧条件，或首帧前复位成功后重新等待。
 * @retval PE_DUPLICATE  与上一次准入的事件号相同，未重复执行控制。
 * @retval PE_REJECTED   重入、首帧故障或执行窗口不合格。
 * @retval PE_INVALID    实例未初始化或缺少必要的调用参数。
 *
 * @note 先分配事件号再检查重入。重入计数增加，但外层快照保持不变。
 */
static Enum_Status F28335_Target_Step(Struct_F28335_Target *Target, uint32_t Now,
                                      const Struct_Drive_In *Frame, const Struct_F28335_Raw *Raw,
                                      const Struct_Drive_Cmd *Simulation)
{
    if (!Target || !Target->RTE.is_Init) return PE_INVALID;
    const uint32_t Evt = Target->Entries++;
    if (Target->is_Busy) {
        ++Target->Reentries;
        return PE_REJECTED;
    }
    Target->is_Busy = true;
    /* 取得本实例独占的本拍快照。重入时不得覆盖外层正在使用的帧。 */
    Struct_Window_State Window = {.Load_ID = Evt + 1U, .Clk = Target->RTE.Clk, .PWM_Available_Mask = 63};
    if (Raw) {
        Target->In.Inst = Target->RTE.Drive.Inst;
        Target->In.Ver = Param_Active_Get(&Target->RTE)->Ver;
        Target->In.Evt = Evt;
        Window.Flt = F28335_Sample_Step(Target, Raw, Evt, Simulation);
    } else {
        if (Target->In.e_Cmd_Input != PE_INPUT_OTHER)
            Target->RTE.Drive.Drive_Cmd_Edge = (Struct_Drive_Cmd_Edge){0};
        if (Frame) Target->In = *Frame;
        else {
            static const Struct_Drive_In Missing = {.is_Service_Released = true};
            Target->In = Missing;
            Target->In.Inst = Target->RTE.Drive.Inst;
            Target->In.Ver = Param_Active_Get(&Target->RTE)->Ver;
        }
        Target->In.Evt = Evt;
        Target->In.Now = Now;
        Target->In.e_Cmd_Input = PE_INPUT_OTHER;
        Target->In.is_Drive_Cmd_New = Target->In.is_Heartbeat_Lost = false;
    }
    Target->e_Status = RTE_Path_Step(&Target->RTE, &Target->In, &Window, &Target->Out,
                            Raw ? PE_PATH_ACTIVE : PE_PATH_FRAME);
    if (Target->e_Status == PE_OK) ++Target->Completed;
    Target->is_Busy = false;
    return Target->e_Status;
}

/** @brief 将外部时标与可缺失的快照交给共享调度入口。 */
Enum_Status F28335_Target_PWM_Step(Struct_F28335_Target *Target, uint32_t Now, const Struct_Drive_In *Frame)
{
    return F28335_Target_Step(Target, Now, Frame, NULL, NULL);
}

/** @brief 要求本拍原码有效地址，命令选择交给本地采集路径。 */
Enum_Status F28335_Target_IO_Step(Struct_F28335_Target *Target, const Struct_F28335_Raw *Raw)
{
    return Raw ? F28335_Target_Step(Target, 0, NULL, Raw, NULL) : PE_INVALID;
}

#if defined(PE_VIRTUAL_IO)
/** @brief 仅在主机路径注入命令，传感器处理仍使用板级原码。 */
Enum_Status F28335_Target_Virtual_Step(Struct_F28335_Target *Target, const Struct_F28335_Raw *Raw,
                                       const Struct_Drive_Cmd *Drive_Cmd)
{
    return Raw && Drive_Cmd ? F28335_Target_Step(Target, 0, NULL, Raw, Drive_Cmd) : PE_INVALID;
}
#endif

/** @brief 先累积相别并处理跳闸，再在本拍出口处理在线 PI 和校零候选。 */
void F28335_Target_Finish(Struct_F28335_Target *Target, uint16_t Trip_Phs_Mask)
{
    Target->Trip_Phs_Mask |= Trip_Phs_Mask;
    if (Target->Trip_Phs_Mask) Target->RTE.Drive.Trip_Bridge_Mask |= Trip_Phs_To_Bridge_Mask(Target->Trip_Phs_Mask);
    if (Trip_Phs_Mask) Drive_RTE_Inhibit(&Target->RTE, &Target->Out, PE_F_TRIP, Target->In.Evt);
    if (Target->e_Status == PE_OK) Param_Calib_PI_Apply(&Target->RTE, &Target->Out);
    Struct_ADC_Zero *Zero = &Target->Zero;
    if (!Zero->is_Ready && Target->Out.Flt && Zero->Cnt)
        Zero->Reason |= PE_ZERO_INTERRUPTED;
    if (Zero->is_Pending) {
        Zero->is_Pending = false;
        if (Zero->Reason || Target->e_Status != PE_OK || Target->RTE.Drive.e_Mode != PE_ADC_CALIB ||
            !Target->RTE.PWM.is_Inhibit_Cmd || Target->Trip_Phs_Mask) {
            Zero->Reason |= PE_ZERO_INTERRUPTED;
            return;
        }
        for (int i = 0; i < 8; ++i) Zero->Offs[i] = Zero->Cand[i];
        Zero->is_Ready = true;
        if (!Target->Com.is_Calibrated && Target->In.e_Cmd_Input != PE_INPUT_OTHER) {
            Target->Com.is_Calibrated = true;
            Target->Com.Calib_us = Target->Com.Now;
            if (Target->Com.is_Seen) Target->Com.Last_us = Target->Com.Now;
        }
    }
}

#if PE_CCS_TUNE
/** @brief 从编辑区只取所选字段，外部不能指定实例权限或直接改写正式标定状态。 */
static Struct_Param_Calib Tune_Request(const volatile Struct_Param_Tune_Req *Req, uint32_t Inst)
{
    const uint16_t Mask = Req->Field_Mask;
    Struct_Param_Calib Request = {.Inst=Inst, .ID=Req->Req_ID, .Base=Req->Base_Ver,
        .is_Authorized=true, .e_Action=(Enum_Param_Calib_Action)Req->Action, .Field_Mask=Mask};
    for (unsigned i=0; i<PE_AXES; ++i) {
        if (Mask & (1U << i)) Request.Kp.X[i] = Req->Edit.Cur_Kp.X[i];
        if (Mask & (16U << i)) Request.Ki.X[i] = Req->Edit.Cur_Ki.X[i];
    }
    if (Mask & PE_TUNE_SPD_KP) Request.Spd_Kp = Req->Edit.Spd_Kp;
    if (Mask & PE_TUNE_SPD_KI) Request.Spd_Ki = Req->Edit.Spd_Ki;
    if (Mask & PE_TUNE_SPD_RATE) Request.Spd_Rate = Req->Edit.Spd_Rate;
    if (Mask & PE_TUNE_RS) Request.Rs = Req->Edit.Rs;
    return Request;
}

/** @brief 只在首次提交时冻结载荷。等待阶段仅读状态，撤销与提交的先后由 ISR 裁决。 */
void F28335_Param_Tune_Step(Struct_F28335_Target *Target)
{
    volatile Struct_Param_Tune *Tune = &Target->Param_Tune;
    const uint16_t Submit = Tune->Req.Submit;
    if (!Submit) return;
    Struct_Drive_RTE *RTE = &Target->RTE;
    Struct_Param_Calib_State *Cal = &RTE->Param_Calib;
    volatile Struct_Param_Tune_Ack *Ack = &Tune->Ack;
    Enum_Param_Calib_Status Status;
    Enum_Tune_Reason Reason;
    if (Ack->Status == PE_QUEUED || Ack->Status == PE_READY) {
        if (Submit == 2 && Cal->Req.e_Action == PE_PI_TUNE) Cal->Cancel = 1;
        Status = Cal->e_Status;
        Reason = Cal->Reason;
    } else {
        const Struct_Param_Calib Request = Tune_Request(&Tune->Req, RTE->Drive.Inst);
        Ack->Req_ID = Request.ID;
        const bool Edit = Request.e_Action == PE_EDIT || Request.e_Action == PE_DEFAULTS;
        const bool Rate = Request.e_Action == PE_SPEED_RATE;
        /* 撤销可能晚于终态回执。仅同号 PI 可重读，由请求入口配对动作和基准，禁止撤销发起新请求。 */
        const bool Late_Cancel = Submit == 2 && Request.e_Action == PE_PI_TUNE && Request.ID == Cal->ID;
        Status = PE_DENIED;
        if ((Submit != 1 && !Late_Cancel) || (Edit && !Request.Field_Mask) ||
            (Rate && Request.Field_Mask != PE_TUNE_SPD_RATE) ||
            (!Edit && !Rate && Request.e_Action != PE_PI_TUNE && Request.Field_Mask))
            Reason = PE_TUNE_BAD_FIELD;
        else {
            Status = Param_Calib_Req(RTE, Request);
            /* 正常请求复用正式入口判断。仅未受理时区分原因，不覆盖在途请求的回执。 */
            if (Request.ID && Request.ID == Cal->ID && Request.Base == Cal->Base &&
                Request.e_Action == Cal->Req.e_Action) Reason = Cal->Reason;
            else if (Request.ID <= Cal->ID) Reason = PE_TUNE_BAD_ID;
            else if (Cal->e_Status == PE_QUEUED || Cal->e_Status == PE_READY) Reason = PE_TUNE_BUSY;
            else if (Request.Base != Param_Active_Get(RTE)->Ver) Reason = PE_TUNE_BAD_VER;
            else Reason = PE_TUNE_BAD_MODE;
        }
    }
    Ack->Reason = Reason;
    Ack->Active_Ver = Param_Active_Get(RTE)->Ver;
    Ack->Applied_Evt = Status == PE_APPLIED ? Cal->Applied_Evt : 0;
    Ack->Status = Status;
    if (Status != PE_READY && Status != PE_QUEUED) Tune->Req.Submit = 0;
}
#endif
