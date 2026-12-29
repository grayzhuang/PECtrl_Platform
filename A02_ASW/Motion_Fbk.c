/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file Motion_Fbk.c
 * @brief 机械角采样、位置连续性检查与控制及保护转速估计。
 */

#include "Motion_Fbk.h"
#include <math.h>

/** @brief 用相邻实测位置更新保护转速，同时以十拍角差驱动从零起步的两级控制滤波。 */
bool Motion_Fbk_Step(Struct_Motion_State *State, const Struct_Drive_Param *Param, float Theta_Mech,
                     uint32_t Time, Struct_Motion *Out)
{
    if (!(Theta_Mech >= 0 && Theta_Mech < PE_TAU_F)) return false;
    Struct_Motion Value = {0};
    Value.Theta_Elec = Ang_Wrap(Theta_Mech*Param->Mtr.Np + Param->Cfg.Theta_Elec_Offs);
    if (!isfinite(Value.Theta_Elec)) return false;
    if (State->is_Pos_Seen) {
        const uint16_t Last = State->Index;
        /* 单拍诊断只使用相邻真实位置，保护首值取第一段实际速度。 */
        float Delta = Theta_Mech - State->Theta_Mech[Last];
        if (Delta > PE_PI_F) Delta -= PE_TAU_F;
        else if (Delta < -PE_PI_F) Delta += PE_TAU_F;
        if (Time - State->Time != Param->Cfg.PWM_Period || fabsf(Delta) > Param->Cfg.Theta_Mech_Step_Max) return false;
        const float Spd = Delta*Param->Spd_Prot_Scale;
        State->Spd_Prot = State->Spd_Ctrl_Fil_2.is_Valid && Param->Spd_Prot_Fil_Coff < 1 ?
            State->Spd_Prot + Param->Spd_Prot_Fil_Coff*(Spd - State->Spd_Prot) : Spd;

        /* 下一槽保存十拍前的机械角。初始零槽由 INIT 期间的连续采样自然覆盖。 */
        const uint16_t Next = Last+1U == PE_MOTION_WINDOW ? 0U : Last+1U;
        float Gap = Theta_Mech - State->Theta_Mech[Next];
        if (Gap > PE_PI_F) Gap -= PE_TAU_F;
        else if (Gap < -PE_PI_F) Gap += PE_TAU_F;
        const float A = Param->Spd_Ctrl_Fil_Coff;
        State->Spd_Ctrl_Fil_1 += A*(Gap*Param->Spd_Ctrl_Scale - State->Spd_Ctrl_Fil_1);
        Value.Spd = State->Spd_Ctrl_Fil_2.Value + A*(State->Spd_Ctrl_Fil_1 - State->Spd_Ctrl_Fil_2.Value);
        Value.Omega_Elec = Value.Spd*Param->Omega_Elec_Scale;
        Value.is_Spd_Ready = true;
        State->Spd_Ctrl_Fil_2 = (Struct_Fil){Value.Spd, true};
        State->Index = Next;
    }
    State->is_Pos_Seen = true;
    State->Theta_Mech[State->Index] = Theta_Mech;
    State->Time = Time;
    *Out = Value;
    return true;
}
