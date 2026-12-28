/* SPDX-License-Identifier: Apache-2.0 */
#include "Product_Cfg.h"
#include "DTP_Ctrl_Internal.h"
#include <math.h>

#define SPEED_FILTER_INV_LIMIT (1.0f / 18.0f)

Struct_Drive_Cfg Product_Cfg_Default(void)
{
    Struct_Drive_Cfg Cfg = {.e_Mtr = CFG_MOTOR};
    Cfg.PWM_Period = 100;
    Cfg.Timeout = 5000;
    Cfg.Pred_Time = 250;
    Cfg.Skew_Time = 20;
    Cfg.Cmd_Time = 3000;
    Cfg.Common_Flt.is_F16_Masked = false;
    Cfg.is_CAN_Rst_Authorized = false;
    Cfg.Spd_Div = 10;
    Cfg.Spd_Phase = 9;
    Cfg.Theta_Mech_Step_Max = 0.1f;
    Cfg.Spd_Prot_Fil_Tau = 0.0002f;
    Cfg.Spd_Kp = 0.05f;
    Cfg.Spd_Ki = 1;
    Cfg.Spd_Rate = 10000;
    Cfg.Spd_Max = 3000;
    Cfg.Release = 8;
    Cfg.Sustained = 12;
    Cfg.Instant = 18;
    Cfg.Mod.Dc_Bus_Volt_Min = 24;
    Cfg.Common_Flt.Dc_Bus_Under_Volt = 25;
    Cfg.Common_Flt.Dc_Bus_Over_Volt = 60;
    Cfg.On_Time = Cfg.Off_Time = 200;
    Cfg.Charge_Time = 200000;
    Cfg.Bridge[0] = Cfg.Bridge[1] = (Struct_Bridge){3, {0.1f, 0.9f}};
    Cfg.Cur_Cmd_Cfg.Trq_Lim = (Struct_Range){-3, 3};
    Cfg.Cur_Cmd_Cfg.Min_Dx = -3;
    Cfg.Cur_Cmd_Cfg.Trq_Factor_Min = 0.001f;
    Cfg.Kp = (Struct_Axes){{1, 1, 2, 2}};
    Cfg.Ki = (Struct_Axes){{1000, 1000, 2000, 2000}};
    Cfg.Cur_PI_Volt_Max = 20;
    Cfg.is_Decouple = true;
    return Cfg;
}

static bool Positive_Valid(float X)
{
    return isfinite(X) && X > 0;
}

bool ASW_Param_Build(const Struct_Drive_Cfg *Cfg, uint32_t Ver, Struct_Drive_Param *Out)
{
    Struct_Drive_Param Param = {.Cfg = {.e_Mtr = MTR_NONE}};
    if (!Cfg || !Out || !Ver) return false;
    const Struct_Mtr_Param *Record = Mtr_Param_Find(Cfg->e_Mtr);
    if (!Mtr_Param_Convert(Record, &Param.Mtr) || !Cur_Cmd_Cfg_Valid(&Cfg->Cur_Cmd_Cfg) ||
        !Cfg->PWM_Period || Cfg->PWM_Period >= Cfg->Timeout || !Cfg->Spd_Div ||
        (Cfg->Startup_Timeout && Cfg->Startup_Timeout <= Cfg->PWM_Period) ||
        Cfg->Spd_Phase >= Cfg->Spd_Div || Cfg->Cmd_Time / Cfg->Spd_Div < Cfg->PWM_Period ||
        !Cfg->Pred_Time || Cfg->Skew_Time > Cfg->Pred_Time || !(fabsf(Cfg->Theta_Elec_Offs) <= 128.0f*PE_TAU_F) ||
        /* 十拍机械位移小于半周，两个端点就能确定方向。 */
        !(Cfg->Theta_Mech_Step_Max > 0 && PE_MOTION_WINDOW*Cfg->Theta_Mech_Step_Max < PE_PI_F) ||
            !Positive_Valid(Cfg->Spd_Prot_Fil_Tau) ||
        !Positive_Valid(Cfg->Spd_Rate) || !Positive_Valid(Cfg->Spd_Max) || !Positive_Valid(Cfg->Cur_PI_Volt_Max) ||
        !isfinite(Cfg->Spd_Kp) || Cfg->Spd_Kp < 0 || !isfinite(Cfg->Spd_Ki) || Cfg->Spd_Ki < 0 ||
        !isfinite(Cfg->Trq_Rate) || Cfg->Trq_Rate < 0 ||
        !(Cfg->Release > 0 && Cfg->Release < Cfg->Sustained && Cfg->Sustained < Cfg->Instant) ||
        !isfinite(Cfg->Instant) || !Positive_Valid(Cfg->Common_Flt.Dc_Bus_Under_Volt) ||
        !(Cfg->Common_Flt.Dc_Bus_Under_Volt < Cfg->Common_Flt.Dc_Bus_Over_Volt) ||
        !isfinite(Cfg->Common_Flt.Dc_Bus_Over_Volt) || !Positive_Valid(Cfg->Mod.Dc_Bus_Volt_Min) ||
        (Cfg->is_Bootstrap && !Cfg->Charge_Time))
        return false;
    for (int j = 0; j < 2; ++j) {
        const Struct_Bridge *Bridge = &Cfg->Bridge[j];
        if (!Bridge_Valid(Bridge) || Bridge->Cur_Peak_Max >= Cfg->Sustained ||
            Bridge->Cur_Peak_Max > 1e18f ||
            (Cfg->is_Bootstrap && (Bridge->Duty.Low > 0.5f || Bridge->Duty.High < 0.5f))) return false;
        Param.Base.Duty[j].Width = Bridge->Duty.High - Bridge->Duty.Low;
        Param.Base.Duty[j].Mid = (Bridge->Duty.High + Bridge->Duty.Low)*0.5f;
    }
    Param.Base.Cur_Peak_Max = Cfg->Bridge[0].Cur_Peak_Max < Cfg->Bridge[1].Cur_Peak_Max ?
                              Cfg->Bridge[0].Cur_Peak_Max : Cfg->Bridge[1].Cur_Peak_Max;
    /* 绑定时确认直给区间内的系数，保存零直轴换算值。 */
    if (!Trq_Factor_Zero_Dx_Bind(&Param.Mtr, &Cfg->Cur_Cmd_Cfg, Param.Base.Cur_Peak_Max,
                                 &Param.Base.Trq_Factor_Zero_Dx)) return false;
    Param.Cfg = *Cfg;
    Param.Ver = Ver;
    Param.Wdg_Shift = Record->Wdg_Shift;
    Param.Ts = (float)Cfg->PWM_Period * 1e-6f;
    /* 与 acquire 的整数微秒对齐，奇数周期只截断半周期。 */
    const uint32_t Half = Cfg->PWM_Period/2U;
    const uint32_t Sample = 0U - Half;
    Param.Sample_Time_Offs = (Sample <= Cfg->Pred_Time ? (float)Sample : -(float)Half)*1e-6f;
    Param.Center_Time_Offs = (float)(Cfg->PWM_Period + Half)*1e-6f;
    Param.Spd_Ts = Param.Ts*Cfg->Spd_Div;
    Param.Spd_Ki_Ts = Cfg->Spd_Ki*Param.Spd_Ts;
    Param.Spd_Inc = Cfg->Spd_Rate*Param.Spd_Ts;
    Param.Trq_Inc = Cfg->Trq_Rate*Param.Ts;
    /* 100 µs 下为 1 ms 滑窗，两级各 0.0471。慢采样时系数最多为 1。 */
    Param.Spd_Ctrl_Scale = PE_RAD_S_TO_RPM_F/(PE_MOTION_WINDOW*Param.Ts);
    Param.Spd_Prot_Scale = PE_RAD_S_TO_RPM_F/Param.Ts;
    Param.Omega_Elec_Scale = (PE_TAU_F/60.0f)*Param.Mtr.Np;
    Param.Spd_Ctrl_Fil_Coff = 471.0f*Param.Ts;
    if (Param.Spd_Ctrl_Fil_Coff > 1) Param.Spd_Ctrl_Fil_Coff = 1;
    /* 超速检测沿用单拍差分。周期达到 18 倍时间常数时系数已舍入为 1。 */
    Param.Spd_Prot_Fil_Coff = Cfg->Spd_Prot_Fil_Tau <= Param.Ts*SPEED_FILTER_INV_LIMIT
              ? 1.0f : 1.0f - expf(-Param.Ts/Cfg->Spd_Prot_Fil_Tau);
    if (!Positive_Valid(Param.Spd_Prot_Fil_Coff) ||
        !isfinite(Param.Spd_Ki_Ts) || !Positive_Valid(Param.Spd_Inc) ||
        (Cfg->Trq_Rate > 0 && !Positive_Valid(Param.Trq_Inc))) return false;
    Param.Gain.is_Decouple = Cfg->is_Decouple;
    Param.Gain.Kp = Cfg->Kp;
    for (int i = 0; i < PE_AXES; ++i) {
        Param.Gain.Ki_Ts.X[i] = Cfg->Ki.X[i]*Param.Ts;
        Param.Gain.Volt[i] = (Struct_Range){-Cfg->Cur_PI_Volt_Max, Cfg->Cur_PI_Volt_Max};
        if (!isfinite(Cfg->Kp.X[i]) || Cfg->Kp.X[i] < 0 ||
            !isfinite(Param.Gain.Ki_Ts.X[i]) || Cfg->Ki.X[i] < 0) return false;
    }
    Param.Derived_Ver = Ver;
    *Out = Param;
    return true;
}
