/* SPDX-License-Identifier: Apache-2.0 */
#include "Product_Cfg.h"
#include "DTP_Ctrl_Internal.h"
#include <math.h>

#define SPEED_FILTER_INV_LIMIT (1.0f / 18.0f)

Struct_Drive_Cfg Product_Cfg_Default(void)
{
    Struct_Drive_Cfg Cfg = {.e_Mtr = CFG_MOTOR};
    Cfg.Period = 100;
    Cfg.Timeout = 5000;
    Cfg.Pred_Time = 250;
    Cfg.Skew_Time = 20;
    Cfg.Cmd_Time = 3000;
    Cfg.Spd_Div = 10;
    Cfg.Spd_Phase = 9;
    Cfg.Max_Step = 0.1f;
    Cfg.Spd_Tau = 0.0002f;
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
    Cfg.Charge_Time = 1000;
    Cfg.Exit_Time = 300;
    Cfg.Total_Time = 1600;
    Cfg.Bridge[0] = Cfg.Bridge[1] = (Struct_Bridge){3, 0, {0.1f, 0.9f}};
    Cfg.Search.Trq = (Struct_Range){-3, 3};
    Cfg.Search.Min_Dx = -3;
    Cfg.Search.Min_Factor = 0.001f;
    Cfg.Search.Cnt = Cfg.Search.Weakening_Start = 1;
    Cfg.Search.is_Derate = true;
    Cfg.Kp = (Struct_Axes){{1, 1, 2, 2}};
    Cfg.Ki = (Struct_Axes){{1000, 1000, 2000, 2000}};
    Cfg.Volt_Max = 20;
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
    if (!Mtr_Param_Convert(Record, &Param.Mtr) || !Search_Valid(&Cfg->Search) ||
        !Cfg->Period || Cfg->Period >= Cfg->Timeout || !Cfg->Spd_Div ||
        (Cfg->Startup_Timeout && Cfg->Startup_Timeout <= Cfg->Period) ||
        Cfg->Spd_Phase >= Cfg->Spd_Div || Cfg->Cmd_Time / Cfg->Spd_Div < Cfg->Period ||
        !Cfg->Pred_Time || Cfg->Skew_Time > Cfg->Pred_Time || !(fabsf(Cfg->Zero) <= 128.0f*PE_TAU_F) ||
        !(Cfg->Max_Step > 0 && Cfg->Max_Step < PE_PI_F) || !Positive_Valid(Cfg->Spd_Tau) ||
        !Positive_Valid(Cfg->Spd_Rate) || !Positive_Valid(Cfg->Spd_Max) || !Positive_Valid(Cfg->Volt_Max) ||
        !isfinite(Cfg->Spd_Kp) || Cfg->Spd_Kp < 0 || !isfinite(Cfg->Spd_Ki) || Cfg->Spd_Ki < 0 ||
        !isfinite(Cfg->Trq_Rate) || Cfg->Trq_Rate < 0 ||
        !(Cfg->Release > 0 && Cfg->Release < Cfg->Sustained && Cfg->Sustained < Cfg->Instant) ||
        !isfinite(Cfg->Instant) || !Positive_Valid(Cfg->Common_Flt.Dc_Bus_Under_Volt) ||
        !(Cfg->Common_Flt.Dc_Bus_Under_Volt < Cfg->Common_Flt.Dc_Bus_Over_Volt) ||
        !isfinite(Cfg->Common_Flt.Dc_Bus_Over_Volt) || !Positive_Valid(Cfg->Mod.Dc_Bus_Volt_Min) ||
        (Cfg->is_Bootstrap && (!Cfg->Charge_Time || !Cfg->Exit_Time || Cfg->Charge_Time >= Cfg->Total_Time)))
        return false;
    for (int j = 0; j < 2; ++j) {
        const Struct_Bridge *Bridge = &Cfg->Bridge[j];
        if (!Bridge_Valid(Bridge) || Bridge->Peak >= Cfg->Sustained ||
            Bridge->Peak > 1e18f) return false;
        Param.Base.Duty[j].Width = Bridge->Duty.High - Bridge->Duty.Low;
        Param.Base.Duty[j].Mid = (Bridge->Duty.High + Bridge->Duty.Low)*0.5f;
    }
    Param.Base.Peak = Cfg->Bridge[0].Peak < Cfg->Bridge[1].Peak ? Cfg->Bridge[0].Peak : Cfg->Bridge[1].Peak;
    /* 配置表的每个候选都必须能作为求解分母，包括首点和弱磁扩展。 */
    if (!Search_Bind(&Param.Mtr, &Cfg->Search, &Param.Base.First_Factor)) return false;
    Param.Cfg = *Cfg;
    Param.Ver = Ver;
    Param.Shift = Record->Shift;
    Param.Period = (float)Cfg->Period * 1e-6f;
    /* 与 acquire 的整数微秒对齐，奇数周期只截断半周期。 */
    const uint32_t Half = Cfg->Period/2U;
    const uint32_t Sample = 0U - Half;
    Param.Sample_Time = (Sample <= Cfg->Pred_Time ? (float)Sample : -(float)Half)*1e-6f;
    Param.Center_Time = (float)(Cfg->Period + Half)*1e-6f;
    Param.Spd_Period = Param.Period*Cfg->Spd_Div;
    Param.Spd_Ki_Ts = Cfg->Spd_Ki*Param.Spd_Period;
    Param.Spd_Inc = Cfg->Spd_Rate*Param.Spd_Period;
    Param.Trq_Inc = Cfg->Trq_Rate*Param.Period;
    /* 周期达到 18 倍时间常数时，单精度系数已舍入为 1，避免 FastRTS 指数表越界。 */
    Param.Spd_Fil_Coff = Cfg->Spd_Tau <= Param.Period*SPEED_FILTER_INV_LIMIT
              ? 1.0f : 1.0f - expf(-Param.Period/Cfg->Spd_Tau);
    if (!Positive_Valid(Param.Spd_Fil_Coff) ||
        !isfinite(Param.Spd_Ki_Ts) || !Positive_Valid(Param.Spd_Inc) ||
        (Cfg->Trq_Rate > 0 && !Positive_Valid(Param.Trq_Inc))) return false;
    Param.Gain.is_Decouple = Cfg->is_Decouple;
    Param.Gain.Kp = Cfg->Kp;
    for (int i = 0; i < PE_AXES; ++i) {
        Param.Gain.Ki_Ts.X[i] = Cfg->Ki.X[i]*Param.Period;
        Param.Gain.Volt[i] = (Struct_Range){-Cfg->Volt_Max, Cfg->Volt_Max};
        if (!isfinite(Cfg->Kp.X[i]) || Cfg->Kp.X[i] < 0 ||
            !isfinite(Param.Gain.Ki_Ts.X[i]) || Cfg->Ki.X[i] < 0) return false;
    }
    Param.Derived_Ver = Ver;
    *Out = Param;
    return true;
}
