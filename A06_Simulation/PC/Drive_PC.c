/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file Drive_PC.c
 * @brief PC 整机回放的输入快照与执行窗口构造。
 */

#include "Drive_PC.h"

/** @brief 位置与两桥采样同刻，以半周期后为装载点、一周期后为作用中心，装载号取下一事件号。 */
Struct_Drive_In PC_Frame_Build(const Struct_Drive_RTE *RTE, uint32_t Evt, uint32_t Now,
                               const float Dc_Bus_Volt_Meas[2], uint16_t Dc_Bus_Volt_Valid_Mask)
{
    Struct_Drive_In In = {0};
    const Struct_Drive_Param *Active = Param_Active_Get(RTE);
    const Struct_Drive_Cfg *Cfg = &Active->Cfg;
    In.Inst = RTE->Drive.Inst;
    In.Sample = In.Evt = Evt;
    In.Now = Now;
    In.Ver = Active->Ver;
    In.Time.Pos_Time = Now;
    In.Time.Sample_Time[0] = In.Time.Sample_Time[1] = Now;
    In.Time.Load_Time = Now + Cfg->PWM_Period/2U;
    In.Time.Center_Time[0] = In.Time.Center_Time[1] = Now + Cfg->PWM_Period;
    In.Time.Clk = RTE->Clk;
    In.Time.Load_ID = Evt + 1U;
    In.Drive_Cmd.Sequence = Evt;
    In.Drive_Cmd.Time = Now;
    In.Drive_Cmd.Owner = 1;
    In.Drive_Cmd.is_Valid = true;
    In.Drive_Cmd.e_Src = PE_TORQUE;
    In.Drive_Cmd.Target = 1.2f;
    In.Drive_Cmd.Trq_Lim = Cfg->Cur_Cmd_Cfg.Trq_Lim;
    In.is_Present = In.is_Pos_Valid = In.is_Self_Test_OK = In.is_Offs_OK = true;
    In.is_PWM_Inhibited = RTE->PWM.is_Inhibit_Cmd && RTE->Drive.e_Mode != PE_BOOTSTRAP;
    In.is_Service_Released = true;
    In.Cur_Phs_Valid_Mask = 63;
    In.Dc_Bus_Volt_Valid_Mask = Dc_Bus_Volt_Valid_Mask;
    for (uint16_t i = 0; i < 6; ++i) In.Identity[i] = i;
    In.Dc_Bus_Volt_Meas[0] = Dc_Bus_Volt_Meas[0];
    In.Dc_Bus_Volt_Meas[1] = Dc_Bus_Volt_Meas[1];
    return In;
}

/** @brief 复制帧内装载号和时钟域，并将可用掩码设为六相齐备。 */
Struct_Window_State PC_Window_Build(const Struct_Drive_In *In)
{
    return (Struct_Window_State){.Load_ID = In->Time.Load_ID, .Clk = In->Time.Clk, .PWM_Available_Mask = 63};
}
