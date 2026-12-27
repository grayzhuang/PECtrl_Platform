/* SPDX-License-Identifier: Apache-2.0 */
#include "Loop_Ctrl.h"
#include "PI_Reg.h"
#include <math.h>

Enum_Status Loop_Ctrl_Init(Struct_Loop_Ctrl *State, const Struct_Loop_Cfg *Cfg)
{
    if (!State) return PE_INVALID;
    const Struct_Loop_Cfg Local_Cfg = Cfg ? *Cfg : (Struct_Loop_Cfg){0};
    *State = (Struct_Loop_Ctrl){0};
    if (!isfinite(Local_Cfg.Kp) || Local_Cfg.Kp < 0 || !isfinite(Local_Cfg.Ki_Ts) || Local_Cfg.Ki_Ts < 0 ||
        !isfinite(Local_Cfg.Lower) || !isfinite(Local_Cfg.Upper) || Local_Cfg.Lower >= Local_Cfg.Upper) return PE_INVALID;
    State->Cfg = Local_Cfg;
    State->is_Init = true;
    return PE_OK;
}

Enum_Status Loop_Ctrl_Step(Struct_Loop_Ctrl *State, const Struct_Sample *In, Struct_Loop_Out *Out)
{
    if (!Out) return PE_INVALID;
    if (!State || !State->is_Init || !In) {
        *Out = (Struct_Loop_Out){0, PE_DISABLED};
        return PE_INVALID;
    }
    *Out = Loop_Step(&State->Loop, &State->Cfg, *In);
    return PE_OK;
}

Struct_Loop_Out Loop_Step(Struct_Loop_State *Loop, const Struct_Loop_Cfg *Cfg, Struct_Sample Sample)
{
    Struct_Loop_Out Out = {0.0f, PE_DISABLED};
    if (Sample.is_Trip || !Sample.is_Valid ||
        !isfinite(Sample.Ref) || !isfinite(Sample.Fbk)) {
        Loop->is_Flt_Latched = true;
    } else if (Sample.is_Rst && !Sample.is_Enb) {
        Loop->is_Flt_Latched = false;
    }

    if (Loop->is_Flt_Latched || !Sample.is_Enb) {
        Loop->Integral = 0.0f;
        Out.e_Mode = Loop->is_Flt_Latched ? PE_FAULT : PE_DISABLED;
        return Out;
    }

    const uint16_t is_Valid = PI_Reg_Step(Sample.Ref - Sample.Fbk,
        Cfg->Kp, Cfg->Ki_Ts, Cfg->Lower, Cfg->Upper,
        Loop->Integral, &Out.Cmd, &Loop->Integral);
    if (is_Valid == 0U) {
        Loop->is_Flt_Latched = true;
        Out.e_Mode = PE_FAULT;
        return Out;
    }
    Out.e_Mode = PE_RUNNING;
    return Out;
}
