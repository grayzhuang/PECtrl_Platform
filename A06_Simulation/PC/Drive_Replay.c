/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file Drive_Replay.c
 * @brief 双三相工程量回放的字段转换、逐拍调度与输出映射。
 */

#include "Drive_Replay.h"
#include <math.h>

/** @brief 分别检查使能的二值性、六相掩码和双桥掩码的整数范围。 */
bool Replay_Fields_Valid(const double *Samples)
{
    return (Samples[8] == 0 || Samples[8] == 1) && Samples[9] >= 0 && Samples[9] <= 63 && Samples[9] == floor(Samples[9]) &&
           Samples[13] >= 0 && Samples[13] <= 3 && Samples[13] == floor(Samples[13]);
}

/** @brief 按输入列覆盖默认帧，禁用时用连续两个请求号编辑电阻并申请采用，完成准备再写帧。 */
bool Replay_In_Read(Struct_Drive_RTE *RTE, uint32_t Evt, const double *Samples, Struct_Drive_In *Frame)
{
    if (!Replay_Fields_Valid(Samples)) return false;
    const float Volt[2] = {(float)Samples[11], (float)Samples[12]};
    Struct_Drive_In In = PC_Frame_Build(RTE, Evt, Evt*Param_Active_Get(RTE)->Cfg.PWM_Period, Volt, (uint16_t)Samples[13]);
    for (int I = 0; I < 6; ++I) In.Cur_Phs_Meas.X[I] = (float)Samples[I];
    In.Theta_Mech = (float)Samples[6];
    In.Drive_Cmd.Target = (float)Samples[7];
    In.Drive_Cmd.is_Enb = Samples[8] != 0;
    In.Cur_Phs_Valid_Mask = (uint16_t)Samples[9];
    if (Samples[10] != 0) {
        if (In.Drive_Cmd.is_Enb || Evt > (UINT32_MAX-2U)/2U) return false;
        Struct_Param_Calib Param_Calib = {.Inst=In.Inst, .ID=2U*Evt+1U, .Base=In.Ver,
            .is_Authorized=true, .e_Action=PE_EDIT, .Rs=(float)Samples[10], .Field_Mask=PE_TUNE_RS};
        if (Param_Calib_Step(RTE,Param_Calib) != PE_IDLE) return false;
        ++Param_Calib.ID;
        Param_Calib.e_Action = PE_APPLY;
        if (Param_Calib_Step(RTE,Param_Calib) != PE_READY) return false;
    }
    *Frame = In;
    return true;
}

/** @brief 前六列取逻辑占空比，其余列复用公共观测映射。 */
void Replay_Out_Write(const Struct_Drive_RTE *RTE, const Struct_Drive_Out *Result, double *Ctrl)
{
    for (int I = 0; I < 6; ++I) Ctrl[I] = Result->Gate_Req.Duty.X[I];
    Sim_Out_Write(RTE, Result, Ctrl);
}

/** @brief 从索引 6 写软件许可、反馈和已提交积分，保留各路径单独生成的前六列。 */
void Sim_Out_Write(const Struct_Drive_RTE *RTE, const Struct_Drive_Out *Result, double *Ctrl)
{
    Ctrl[6] = !RTE->PWM.is_Inhibit_Cmd;
    for (int i = 0; i < 4; ++i) {
        Ctrl[7+i] = Result->Cur_Fbk.X[i];
        Ctrl[11+i] = RTE->Drive.Ctrl.Cur.Integral.X[i];
    }
    Ctrl[15] = Result->Flt;
    Ctrl[16] = Result->Gate_Req.Ver ? Result->Gate_Req.Ver : Param_Active_Get(RTE)->Ver;
    Ctrl[17] = Result->e_Mode;
    Ctrl[18] = Param_Active_Get(RTE)->Mtr.Rs;
}

/** @brief 由工程量快照构造执行窗口，仅为可回放的调度状态写出结果。 */
bool Drive_Replay_Step(Struct_Drive_RTE *RTE, uint32_t Evt, const double *Samples, double *Ctrl)
{
    Struct_Drive_In In;
    if (!Replay_In_Read(RTE, Evt, Samples, &In)) return false;
    Struct_Window_State Window = PC_Window_Build(&In);
    Struct_Drive_Out Result;
    const Enum_Status e_Status = Drive_RTE_Step(RTE,&In,&Window,&Result);
    if (!Replay_Status_Valid(e_Status)) return false;
    Replay_Out_Write(RTE, &Result, Ctrl);
    return true;
}
