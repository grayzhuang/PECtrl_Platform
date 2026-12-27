/* SPDX-License-Identifier: Apache-2.0 */
#include "Drive_PC.h"

Struct_Drive_In PC_Frame_Build(const Struct_Drive_RTE *RTE, uint32_t Evt, uint32_t Now,
                               const float Dc_Bus_Volt_Meas[2], uint16_t Bus_Mask)
{
    Struct_Drive_In In = {0};
    const Struct_Drive_Cfg *Cfg = &RTE->Active.Cfg;
    In.Inst = RTE->Drive.Inst;
    In.Sample = In.Evt = Evt;
    In.Now = Now;
    In.Ver = RTE->Active.Ver;
    In.Time.Pos_Time = Now;
    In.Time.Sample_Time[0] = In.Time.Sample_Time[1] = Now;
    In.Time.Load_Time = Now + Cfg->Period/2U;
    In.Time.Center_Time[0] = In.Time.Center_Time[1] = Now + Cfg->Period;
    In.Time.Clk = RTE->Clk;
    In.Time.Load_ID = Evt + 1U;
    In.Cmd.Sequence = Evt;
    In.Cmd.Time = Now;
    In.Cmd.Owner = 1;
    In.Cmd.is_Valid = true;
    In.Cmd.e_Src = PE_TORQUE;
    In.Cmd.Target = 1.2f;
    In.Cmd.Trq = Cfg->Search.Trq;
    In.is_Present = In.is_Pos_Valid = In.is_Self_Test_OK = In.is_Offs_OK = true;
    In.is_Inhibited = RTE->PWM.is_Inhibited;
    In.is_Service_Released = true;
    In.Valid_Mask = 63;
    In.Bus_Mask = Bus_Mask;
    for (uint16_t i = 0; i < 6; ++i) In.Identity[i] = i;
    In.Dc_Bus_Volt_Meas[0] = Dc_Bus_Volt_Meas[0];
    In.Dc_Bus_Volt_Meas[1] = Dc_Bus_Volt_Meas[1];
    return In;
}

Struct_Window_State PC_Window_Build(const Struct_Drive_In *In)
{
    return (Struct_Window_State){.Load_ID = In->Time.Load_ID, .Clk = In->Time.Clk, .Available_Mask = 63};
}
