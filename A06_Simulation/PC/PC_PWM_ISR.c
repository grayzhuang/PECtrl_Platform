/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file PC_PWM_ISR.c
 * @brief PC 虚拟外设的采样编码、板级 ISR 调度及观测导出。
 */

#include "PC_PWM_ISR.h"
#include <math.h>
#include <string.h>
#include <float.h>

/** @brief 先校验启动选项，默认设置直接复用，手动设置走停机重配入口。 */
bool PC_ADC_Init(Struct_F28335_Target *Target, const double Opt[4])
{
    if (!Target || !Target->RTE.is_Init || Target->Entries || !Opt ||
        !(Opt[0] == 0 || Opt[0] == 1) || !(Opt[1] == 0 || Opt[1] == 1) ||
        !(Opt[2] >= 0 && Opt[2] < 4095) || !(Opt[3] > 0 && Opt[3] <= FLT_MAX)) return false;
    if (Opt[0] == 0 && Opt[1] == 0 && Opt[2] == 0 && Opt[3] == 1 && Target->ADC.Active.Ver == 1)
        return true;
    const Struct_ADC_Cfg Cfg = {Opt[0] ? PE_ADC_MANUAL : PE_ADC_AUTO,
                            Opt[1] ? PE_ADC_MANUAL : PE_ADC_AUTO, (float)Opt[2], (float)Opt[3]};
    return F28335_ADC_Cfg_Apply(Target, &Cfg, Target->ADC.Active.Ver, 0, true, true) == PE_OK;
}

/**
 * @brief 将模拟引脚电压量化为 12 位 ADC 码。
 *
 * 模拟前端以 0..3 V 对应 12 位 ADC。五个码的公共地偏移与通道零点均为合成值。
 * 这里只做传感器正向映射，地/参考校正及零偏扣除由固件执行。
 *
 * @param[in]  Volt  模拟前端的引脚电压，V
 *
 * @return 饱和到 0 至 4095 的原码，非有限输入取 4095。
 */
static uint16_t ADC_Code(double Volt)
{
    if (!isfinite(Volt)) return 4095;
    const double Code = 5 + floor(Volt*(4095.0/3.0) + 0.5);
    return Code <= 0 ? 0 : Code >= 4095 ? 4095 : (uint16_t)Code;
}

/**
 * @brief 按板级通道顺序合成 ADC 和旋变原码，并按事件号注入指定异常。
 *
 * @param[in]   Target   本实例的板级采集、通信与控制上下文
 * @param[in]   Opt      主机时序、命令模式与故障注入选项
 * @param[in]   Samples  按回放端口顺序排列的 14 列输入
 * @param[in]   Evt      本拍控制事件号
 * @param[out]  Raw      板级原码帧及采集状态
 */
static void Raw_Sample_Step(const Struct_F28335_Target *Target, const Struct_ISR_Opt *Opt,
                            const double *Samples, uint32_t Evt, Struct_F28335_Raw *Raw)
{
    /* 模型零时刻对应第一过零中断，初始锁存值来自静止、无流的前一峰值。 */
    Raw->IRQ_Time = (Evt+1U)*Param_Active_Get(&Target->RTE)->Cfg.PWM_Period;
    Raw->is_PWM_Inhibited = Target->RTE.PWM.is_Inhibit_Cmd && Target->Out.Gate_Req.e_Gate != PE_GATE_BOOT;
    Raw->e_Pos_Status = PE_RDC_TIMEOUT;
    if (isfinite(Samples[6]) && Evt != Opt->RDC_Timeout_At) {
        const double Turn = Samples[6] / 6.2831853071795864769;
        const uint16_t Mech_Code = (uint16_t)floor((Turn-floor(Turn))*4096.0 + 0.5);
        const uint16_t High = (Mech_Code + 4025U) & 4095U;
        const uint16_t Low = Evt == Opt->RDC_Flt_At ? PE_RDC_LOS : 0;
        F28335_RDC_Decode(Raw,High,Low);
        Raw->e_Pos_Status = PE_RDC_OK;
    }
    Raw->is_ADC_Ready = Evt != Opt->ADC_Miss_At;
    if (!Raw->is_ADC_Ready) return;
    /* ADCRESULT0..11 的引脚顺序与 PC 输入 ABCUVW 顺序不同。 */
    const uint16_t Pin[6] = {1,0,4,2,3,5};
    const double Mid[8] = {1.654,1.647,1.656,1.645,1.657,1.644,1.652,1.649};
    for (int I = 0; I < 6; ++I) {
        const double V = Mid[I] + Samples[I]/24.99;
        Raw->ADC[Pin[I]] = ((uint16_t)Samples[9] & (1U << I)) ? ADC_Code(V) : 4095;
    }
    if (Evt == Opt->Bad_Zero_At) Raw->ADC[1] = ADC_Code(1.72);
    Raw->ADC[6] = ((uint16_t)Samples[13] & 1U) ? ADC_Code(Samples[11]/99.920457) : 4095;
    Raw->ADC[9] = ((uint16_t)Samples[13] & 2U) ? ADC_Code(Samples[12]/99.920457) : 4095;
    /* 正常峰值处三上管均关断。封锁时按理想反并联二极管的反向续流估计母线电流。
     * 两路仅参与启动校零与观测，不作为控制反馈。 */
    for (int J = 0; J < 2; ++J) {
        double Cur = 0;
        if (Raw->is_PWM_Inhibited)
            for (int I = 0; I < 3; ++I) Cur += fmin(0,Samples[J*3+I]);
        Raw->ADC[7+J] = ADC_Code(Mid[6+J] + Cur/24.99);
    }
    Raw->ADC[10] = ADC_Code(0);
    Raw->ADC[11] = ADC_Code(2.048);
}

/**
 * @brief 将共差模四轴量按轴序复制到连续观测列。
 *
 * @param[out]  Dst   可容纳四个浮点分量的起始地址
 * @param[in]   Axes  共模 d、q 与差模 d、q 分量，与对应相分量同单位
 */
static void Axes_Write(float *Dst, Struct_Axes Axes)
{
    memcpy(Dst, Axes.X, sizeof Axes.X);
}

/**
 * @brief 从控制器留存数据提取浮点观测量、原码和整数事件。
 *
 * 从控制器留存的读点、候选和正式状态取数，不调用算法。掩码与序号保持整数。
 *
 * @param[in]   Target         本实例的板级采集、通信与控制上下文
 * @param[in]   Raw            原码采集帧，工程量模式传 NULL
 * @param[in]   is_Had_Offs    本拍入口时零偏是否已经生效
 * @param[in]   Trip_Phs_Mask  按 ABCUVW 排列的六相跳闸位
 * @param[out]  Diag           按诊断端口目录排列的浮点观测量
 * @param[out]  Evt            按事件端口目录排列的整数记录
 */
static void ISR_Obs_Step(const Struct_F28335_Target *Target, const Struct_F28335_Raw *Raw,
                         bool is_Had_Offs, uint16_t Trip_Phs_Mask, float *Diag, uint32_t *Evt)
{
    const Struct_Drive_RTE *RTE = &Target->RTE;
    const Struct_Drive_In *In = &Target->In;
    const Struct_Drive_Out *Out = &Target->Out;
    const Struct_Spd_State *Spd = &RTE->Drive.Ctrl.Spd;
    Diag[PE_DIAG_SPEED_FBK] = Out->Spd_Fbk;
    Diag[PE_DIAG_SPEED_NOW] = Out->Motion.Spd;
    Diag[PE_DIAG_OMEGA_ELEC] = Out->Motion.Omega_Elec;
    Diag[PE_DIAG_THETA_ELEC] = Out->Motion.Theta_Elec;
    Diag[PE_DIAG_SPEED_RAMP] = Spd->Spd_Ramp;
    Diag[PE_DIAG_SPEED_INTEGRAL] = Spd->Integral;
    Diag[PE_DIAG_TORQUE_HOLD] = Spd->Trq_Cmd;
    Diag[PE_DIAG_TORQUE_READ] = Out->Cur_Cmd.Trq_Read;
    Diag[PE_DIAG_TORQUE_EST] = Out->Cur_Cmd.Point.Trq_Est;
    Diag[PE_DIAG_SCALE_ABC] = Out->PWM_Mod.Scale[0];
    Diag[PE_DIAG_SCALE_UVW] = Out->PWM_Mod.Scale[1];
    Diag[PE_DIAG_SPAN_ABC] = Out->PWM_Mod.Span[0];
    Diag[PE_DIAG_SPAN_UVW] = Out->PWM_Mod.Span[1];
    Axes_Write(Diag + PE_DIAG_I_REF_MD, Out->Cur_Cmd.Point.Cur);
    Axes_Write(Diag + PE_DIAG_I_FBK_MD, Out->Cur_Fbk);
    Axes_Write(Diag + PE_DIAG_U_PI_PRE_SAT_MD, Out->Cur_Reg.Volt_PI_Pre_Sat);
    Axes_Write(Diag + PE_DIAG_U_FF_MD, Out->Cur_Reg.Volt_Ff);
    Axes_Write(Diag + PE_DIAG_U_CMD_MD, Out->Cur_Reg.Volt_Cmd);
    Axes_Write(Diag + PE_DIAG_INT_OLD_MD, Out->Cur_Integral_Old);
    Axes_Write(Diag + PE_DIAG_INT_CAND_MD, Out->Cur_Reg.Integral_Cand);
    Axes_Write(Diag + PE_DIAG_INT_STATE_MD, RTE->Drive.Ctrl.Cur.Integral);

    Evt[PE_EVT_INSTANCE] = In->Inst;
    Evt[PE_EVT_EVENT] = In->Evt;
    Evt[PE_EVT_SAMPLE] = In->Sample;
    Evt[PE_EVT_VERSION] = Out->Gate_Req.Ver ? Out->Gate_Req.Ver : Param_Active_Get(RTE)->Ver;
    Evt[PE_EVT_MODE] = Out->e_Mode;
    Evt[PE_EVT_FAULTS] = Out->Flt;
    Evt[PE_EVT_SPEED_DUE] = Target->e_Status == PE_OK && RTE->is_Spd_Due;
    Evt[PE_EVT_SPEED_CALLED] = Out->is_Spd_Ctrl_Called;
    Evt[PE_EVT_SPEED_CTRL_VALID] = Spd->is_Valid;
    Evt[PE_EVT_SPEED_UPDATED] = Out->is_Spd_Ctrl_Called && Spd->is_Valid && Spd->Evt == In->Evt;
    Evt[PE_EVT_TORQUE_ORIGIN] = Out->Cur_Cmd.Origin;
    Evt[PE_EVT_CUR_CMD_VALID] = Out->Cur_Cmd.is_Valid;
    Evt[PE_EVT_CUR_CMD_EVENT] = Out->Cur_Cmd.Evt;
    Evt[PE_EVT_CUR_LOOP_CALLED] = Out->is_Cur_Ctrl_Called;
    Evt[PE_EVT_CUR_INT_COMMIT] = Out->is_Cur_Ctrl_Called && Out->Gate_Req.is_Valid && !Out->PWM_Mod.Span_Lim_Mask;
    Evt[PE_EVT_CUR_PI_LIMIT_MASK] = Out->Cur_Reg.PI_Lim_Mask;
    Evt[PE_EVT_MOD_LIMIT_MASK] = Out->PWM_Mod.Span_Lim_Mask;
    Evt[PE_EVT_BUS_LATCHED] = Target->RTE.Drive.Bus_Latched;
    Evt[PE_EVT_PWM_REQ_VALID] = Out->Gate_Req.is_Valid;
    Evt[PE_EVT_LOAD_ID] = In->Time.Load_ID;
    Evt[PE_EVT_ASW_CALLS] = RTE->Calls;
    Evt[PE_EVT_SAMPLE_US] = In->Time.Sample_Time[0];
    Evt[PE_EVT_POSITION_US] = In->Time.Pos_Time;
    Evt[PE_EVT_LOAD_US] = In->Time.Load_Time;
    Evt[PE_EVT_CENTER_US] = In->Time.Center_Time[0];
    Evt[PE_EVT_EXIT_TRIP_PHASE_MASK] = Trip_Phs_Mask;
    Evt[PE_EVT_SPEED_FBK_READY] = Out->Motion.is_Spd_Ready;
    Evt[PE_EVT_WAITING] = Out->is_Waiting;
    Evt[PE_EVT_SPEED_MODE] = In->Drive_Cmd.e_Src == PE_SPEED;
    for (int i = 0; i < 6; ++i) {
        Diag[PE_DIAG_ADC_I_A+i] = In->Cur_Phs_Meas.X[i];
        Evt[PE_EVT_CMP_A+i] = RTE->PWM.Cmp[i];
    }
    for (int i = 0; i < 2; ++i) {
        Diag[PE_DIAG_ADC_I_DC1+i] = Target->Dc_Cur[i];
        Diag[PE_DIAG_ADC_V_DC1+i] = In->Dc_Bus_Volt_Meas[i];
    }
    Diag[PE_DIAG_THETA_MECH] = In->Theta_Mech;
    for (int i = 0; i < 8; ++i) Diag[PE_DIAG_OFFSET_A+i] = Target->Zero.Offs[i];
    Evt[PE_EVT_RAW_IO] = Raw != NULL;
    Evt[PE_EVT_ADC_READY] = Raw && Raw->is_ADC_Ready;
    for (int i = 0; i < 12; ++i) Evt[PE_EVT_ADC0+i] = Raw ? Raw->ADC[i] : 0;
    Evt[PE_EVT_RDC_WORD] = Raw ? Raw->Pos_Word : 0;
    Evt[PE_EVT_RDC_STATUS] = Raw ? Raw->e_Pos_Status : 0;
    Evt[PE_EVT_RDC_FAULT] = Raw ? Raw->RDC_Flt : 0;
    Evt[PE_EVT_RDC_FLAGS] = Target->RDC.Flt;
    Evt[PE_EVT_POSITION_VALID] = In->is_Pos_Valid;
    Evt[PE_EVT_PHASE_CURRENT_VALID_MASK] = In->Cur_Phs_Valid_Mask;
    Evt[PE_EVT_BUS_VOLTAGE_VALID_MASK] = In->Dc_Bus_Volt_Valid_Mask;
    Evt[PE_EVT_IDC_VALID_MASK] = Target->Dc_Cur_Valid_Mask;
    Evt[PE_EVT_ZERO_COUNT] = Target->Zero.Cnt;
    Evt[PE_EVT_ZERO_READY] = Target->Zero.is_Ready;
    Evt[PE_EVT_ZERO_REASON] = Target->Zero.Reason;
    Evt[PE_EVT_ZERO_BAD_CH_MASK] = Target->Zero.Bad_Ch_Mask;
    Evt[PE_EVT_OFFSETS_USED] = Raw && is_Had_Offs && In->is_Present && In->Cur_Phs_Valid_Mask == 63;
    Evt[PE_EVT_SELF_TEST] = In->is_Self_Test_OK;
    Evt[PE_EVT_DRIVE_ENABLE] = In->Drive_Cmd.is_Enb;
    Evt[PE_EVT_ADC_MISSES] = Target->ADC_Misses;
    const Struct_ADC_Quality *ADC_Quality = &In->ADC;
    const Struct_ADC_Data *Frame = &Target->ADC.Frame;
    Diag[PE_DIAG_ADC_ZERO_CODE] = Raw ? Frame->Zero_Code : 0;
    Diag[PE_DIAG_ADC_GAIN] = Raw ? Frame->Gain : 0;
    Diag[PE_DIAG_ADC_SCALE] = Raw ? Frame->Scale : 0;
    for (int i = 0; i < 10; ++i) Diag[PE_DIAG_ADC_V_A+i] = Raw ? Frame->Volt[i] : 0;
    Evt[PE_EVT_ADC_VERSION] = ADC_Quality->Ver;
    Evt[PE_EVT_ADC_MANUAL] = Raw ? Frame->Manual_Mask : 0;
    Evt[PE_EVT_ADC_RECEIVED] = ADC_Quality->Received_Mask;
    Evt[PE_EVT_ADC_SATURATED] = ADC_Quality->Sat_Mask;
    Evt[PE_EVT_ADC_LOW] = ADC_Quality->Low_Mask;
    Evt[PE_EVT_ADC_HIGH] = ADC_Quality->High_Mask;
    Evt[PE_EVT_ADC_FAILED] = ADC_Quality->Failed_Mask;
    Evt[PE_EVT_ADC_RECOVERY] = ADC_Quality->Recovery_Mask;
    Evt[PE_EVT_ADC_BUS_SAT] = ADC_Quality->Bus_Sat_Mask;
    Evt[PE_EVT_ADC_BUS_FAIL] = ADC_Quality->Bus_Failed_Mask;
    Evt[PE_EVT_ADC_REASON] = ADC_Quality->Reason;
    Evt[PE_EVT_ADC_FIRST] = Target->ADC.is_Recorded;
    Evt[PE_EVT_ADC_FIRST_EVENT] = Target->ADC.First.Evt;
    Evt[PE_EVT_ADC_FIRST_SAMPLE] = Target->ADC.First.Sample;
    Evt[PE_EVT_ADC_FIRST_REASON] = Target->ADC.First.Reason;
}

/**
 * @brief 用拍初入口计数匹配注入事件，完成出口跳闸复核后才导出控制结果和成对观测。
 *
 * 原码路径首拍预置半周期比较值。后续禁止输出时也可能留有比较值，
 * 因此导出占空比和本拍普通 PWM 许可须分别读取。
 */
bool PC_PWM_ISR(Struct_F28335_Target *Target, const Struct_ISR_Opt *Opt,
                const double Samples[PE_REPLAY_INPUTS], double Ctrl[PE_REPLAY_OUTPUTS],
                float Diag[PE_DIAG_COUNT], uint32_t Evt[PE_EVT_COUNT])
{
    if (!Target || !Opt || !Samples || !Ctrl || !Target->RTE.is_Init || Target->is_Busy) return false;
    Enum_Status e_Status;
    Struct_F28335_Raw Raw = {0};
    const uint32_t k = Target->Entries;
    const bool is_Had_Offs = Target->Zero.is_Ready;
    if (Opt->is_Raw_IO) {
        if (!Opt->is_Board_Timing || Samples[10] != 0 || !Replay_Fields_Valid(Samples)) return false;
        Raw_Sample_Step(Target,Opt,Samples,k,&Raw);
        if (!k)
            for (int i = 0; i < 6; ++i) Target->RTE.PWM.Cmp[i] = Target->TBPRD/2U;
        Struct_Drive_Cmd Drive_Cmd;
        Drive_Cmd.is_Enb = Samples[8]!=0;
        Drive_Cmd.Target = (float)Samples[7];
        Drive_Cmd.e_Src = Opt->is_Spd_Mode ? PE_SPEED : PE_TORQUE;
        e_Status = F28335_Target_Virtual_Step(Target, &Raw, &Drive_Cmd);
    } else {
        Struct_Drive_In In;
        if (!Replay_In_Read(&Target->RTE,k,Samples,&In)) return false;
        if (Opt->is_Board_Timing) {
            const uint32_t Period = Param_Active_Get(&Target->RTE)->Cfg.PWM_Period;
            In.Time.Sample_Time[0] = In.Time.Sample_Time[1] = In.Now - Period/2U;
            In.Time.Load_Time = In.Now + Period;
            In.Time.Center_Time[0] = In.Time.Center_Time[1] = In.Time.Load_Time + Period/2U;
        }
        if (Opt->is_Spd_Mode) In.Drive_Cmd.e_Src = PE_SPEED;
        e_Status = F28335_Target_PWM_Step(Target, In.Now, &In);
    }
    const uint16_t Trip_Phs_Mask = Opt->Exit_Trip_At == k ? 1 : 0;
    F28335_Target_Finish(Target, Trip_Phs_Mask);
    if (!Replay_Status_Valid(e_Status)) return false;
    /* 原码路径导出量化后的候选值，首次命令前为半周期。Plant 自行装载和封锁。 */
    if (Opt->is_Raw_IO) {
        for (int i = 0; i < 6; ++i)
            Ctrl[i] = (double)Target->RTE.PWM.Cmp[i]/Target->TBPRD;
        Sim_Out_Write(&Target->RTE, &Target->Out, Ctrl);
    } else {
        Replay_Out_Write(&Target->RTE, &Target->Out, Ctrl);
    }
    if (Diag && Evt) ISR_Obs_Step(Target,Opt->is_Raw_IO ? &Raw : NULL,is_Had_Offs,Trip_Phs_Mask,Diag,Evt);
    return true;
}
