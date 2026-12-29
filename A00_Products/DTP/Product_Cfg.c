/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file Product_Cfg.c
 * @brief 双三相产品默认配置、参数校验与离散系数构建。
 */

#include "Product_Cfg.h"
#include "DTP_PMSM/DTP_PMSM_Ctrl_Internal.h"
#include <math.h>

#define SPEED_FILTER_INV_LIMIT (1.0f / 18.0f)

/** @brief 只填写原始物理参数及策略，离散系数统一由 ASW_Param_Build 计算。 */
Struct_Drive_Cfg Product_Cfg_Default(void)
{
    /* 合成配置，仅供软件验证。编辑下列原始值，离散系数由 ASW_Param_Build 计算。 */
    Struct_Drive_Cfg Cfg = {.e_Mtr = CFG_MOTOR}; /* 默认型号在 Product_Cfg.h 选择 */

    /* C01  控制时序 ------------------------------------------------------- */
    Cfg.PWM_Period = 100U;                /* PWM 与电流环周期，μs */
    Cfg.Spd_Div    = 10U;                 /* 速度环周期包含的准入拍数 */
    Cfg.Spd_Phase  = 9U;                  /* 从 0 开始计数，须小于 Spd_Div */

    /* C02  位置反馈 ------------------------------------------------------- */
    Cfg.Theta_Elec_Offs = 0.0f;           /* 旋变装配电角零偏，rad */

    /* C03  电流环 --------------------------------------------------------- */
    Cfg.Kp = (Struct_Axes){.X = {         /* 比例增益，V/A */
        [PE_MD] = 1.0f,                   /* 共模 d 轴 */
        [PE_MQ] = 1.0f,                   /* 共模 q 轴 */
        [PE_DD] = 2.0f,                   /* 差模 d 轴 */
        [PE_DQ] = 2.0f,                   /* 差模 q 轴 */
    }};
    Cfg.Ki = (Struct_Axes){.X = {         /* 连续积分增益，V/(A·s)，无需预乘周期 */
        [PE_MD] = 1000.0f,                /* 共模 d 轴 */
        [PE_MQ] = 1000.0f,                /* 共模 q 轴 */
        [PE_DD] = 2000.0f,                /* 差模 d 轴 */
        [PE_DQ] = 2000.0f,                /* 差模 q 轴 */
    }};
    Cfg.Cur_PI_Volt_Max = 20.0f;          /* 各轴 PI 输出的对称限幅，V */
    Cfg.is_Decouple     = true;           /* true 启用电流环解耦 */

    /* C04  速度环 · 给定限幅与超速保护共用 Spd_Max ------------------------ */
    Cfg.Spd_Kp   = 0.05f;                 /* 比例增益，N·m/(r/min) */
    Cfg.Spd_Ki   = 1.0f;                  /* 连续积分增益，N·m/((r/min)·s) */
    Cfg.Spd_Rate = 10000.0f;              /* 速度给定斜率，(r/min)/s */

    /* C05  转矩给定 ------------------------------------------------------- */
    Cfg.Trq_Rate = 0.0f;                  /* N·m/s，0 关闭转矩斜坡 */
    Cfg.Cur_Cmd_Cfg.Trq_Lim = (Struct_Range){
        .Low  = -3.0f,                    /* 整机负向转矩下限，N·m */
        .High =  3.0f,                    /* 整机正向转矩上限，N·m */
    };

    /* C06  电流给定 ------------------------------------------------------- */
    Cfg.Cur_Cmd_Cfg.Min_Dx              = -3.0f;    /* 直轴电流下限，A */
    Cfg.Cur_Cmd_Cfg.Trq_Factor_Min      = 0.001f;   /* 转矩系数须严格大于此值，N·m/A */
    Cfg.Cur_Cmd_Cfg.Harm_Cnt            = 0U;       /* 0 关闭谐波给定，Harm 表留空 */
    Cfg.Cur_Cmd_Cfg.Harm_Omega_Elec_Max = 0.0f;     /* 启用谐波时须填正的电角速度上限，rad/s */

    /* C07  双桥限幅与调制 · Duty 为无量纲占空比 --------------------------- */
    Cfg.Bridge[0] = (Struct_Bridge){      /* ABC 桥 */
        .Cur_Peak_Max = 3.0f,             /* 相电流峰值上限，A */
        .Duty = {.Low = 0.1f, .High = 0.9f},
    };
    Cfg.Bridge[1] = (Struct_Bridge){      /* UVW 桥 */
        .Cur_Peak_Max = 3.0f,             /* 相电流峰值上限，A */
        .Duty = {.Low = 0.1f, .High = 0.9f},
    };
    Cfg.Mod.Dc_Bus_Volt_Min = 24.0f;      /* 仅用于调制换算，欠压动作值见下方，V */

    /* 保护  相电流 · 六相按绝对值独立判断和计时 --------------------------- */
    Cfg.Release   =  8.0f;                /* 低于此值才满足电流恢复条件，A */
    Cfg.Sustained = 12.0f;                /* 达到此值开始持续过流确认，A */
    Cfg.Instant   = 18.0f;                /* 达到此值立即确认过流，A */
    Cfg.On_Time   = 200U;                 /* 持续过流确认时间，μs */
    Cfg.Off_Time  = 200U;                 /* 电流恢复确认时间，μs */

    /* 保护  直流母线 · 两桥共用阈值，分桥、分方向计时 --------------------- */
    Cfg.Common_Flt.Dc_Bus_Under_Volt = 25.0f;   /* 欠压，低于或等于此值，V */
    Cfg.Common_Flt.Dc_Bus_Over_Volt  = 60.0f;   /* 过压，高于或等于此值，V */
    Cfg.Common_Flt.On_Time           = 0U;      /* 动作确认，μs，0 表示首个合格样本即确认 */
    Cfg.Common_Flt.Off_Time          = 0U;      /* 恢复确认，μs，0 表示首个合格样本即确认 */

    /* 保护  位置与速度 ---------------------------------------------------- */
    Cfg.Theta_Mech_Step_Max = 0.1f;       /* 单拍机械角增量绝对值上限，rad */
    Cfg.Spd_Prot_Fil_Tau    = 0.0002f;    /* 超速检测滤波时间常数，s */
    Cfg.Spd_Max             = 3000.0f;    /* 给定限幅，保护转速绝对值达到即动作，r/min */

    /* 保护  时序与通信 ---------------------------------------------------- */
    Cfg.Timeout         = 5000U;          /* 首帧及运行首令等待期限，μs */
    Cfg.Pred_Time       = 250U;           /* 预测时间范围，μs */
    Cfg.Skew_Time       = 20U;            /* 两桥采样时刻允许的最大偏差，μs */
    Cfg.Cmd_Time        = 3000U;          /* 通用命令有效期及速度环输出保持期限，μs */
    Cfg.Common_Flt.is_F16_Masked = false;       /* true 屏蔽 F16 锁存，仍记录断联 */

    /* 启动与权限 ---------------------------------------------------------- */
    Cfg.Startup_Timeout       = 0U;       /* μs，0 时沿用 Timeout，F28335_Target_Init 补板级值 */
    Cfg.is_Bootstrap          = false;    /* F28335_Main.c 在板端启动时改为 true */
    Cfg.Charge_Time           = 200000U;  /* 自举到 Run 的等待时间，μs */
    Cfg.is_CAN_Rst_Authorized = false;    /* 是否授权 CAN 请求软件复位 */

    return Cfg;
}

/* 参数校验与派生 ---------------------------------------------------------- */

/** @brief 判断输入是否为有限正数。 */
static bool Positive_Valid(float X)
{
    return isfinite(X) && X > 0;
}

/** @brief 先绑定电机与桥约束，在局部组内离散化并检查派生量，最后整组发布。 */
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
    /* PWM 周期决定电流积分步长和转矩斜坡，速度任务再按分频换算积分增益与速度步长。 */
    Param.Ts = (float)Cfg->PWM_Period * 1e-6f;
    /* 与 acquire 的整数微秒对齐，奇数周期只截断半周期。 */
    const uint32_t Half = Cfg->PWM_Period/2U;
    const uint32_t Sample = 0U - Half;
    Param.Sample_Time_Offs = (Sample <= Cfg->Pred_Time ? (float)Sample : -(float)Half)*1e-6f;
    Param.Center_Time_Offs = (float)(Cfg->PWM_Period + Half)*1e-6f;
    Param.Spd_Ts = Param.Ts*Cfg->Spd_Div;
    if (!PI_Param_Prepare(&Param, 15U, true)) return false;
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
        !Positive_Valid(Param.Spd_Inc) ||
        (Cfg->Trq_Rate > 0 && !Positive_Valid(Param.Trq_Inc))) return false;
    Param.Gain.is_Decouple = Cfg->is_Decouple;
    for (int i = 0; i < PE_AXES; ++i) {
        Param.Gain.Volt[i] = (Struct_Range){-Cfg->Cur_PI_Volt_Max, Cfg->Cur_PI_Volt_Max};
    }
    Param.Derived_Ver = Ver;
    *Out = Param;
    return true;
}

/** @brief 初始化和标定共用连续增益检查，积分增益只乘一次对应环的周期。 */
bool PI_Param_Prepare(Struct_Drive_Param *Param, uint16_t Axes, bool Spd)
{
    const Struct_Drive_Cfg *Cfg = &Param->Cfg;
    for (unsigned i = 0; i < PE_AXES; ++i) {
        if (!(Axes & (1U << i))) continue;
        const float Inc = Cfg->Ki.X[i] * Param->Ts;
        if (!isfinite(Cfg->Kp.X[i]) || Cfg->Kp.X[i] < 0 || !isfinite(Inc) || Cfg->Ki.X[i] < 0)
            return false;
        Param->Gain.Kp.X[i] = Cfg->Kp.X[i];
        Param->Gain.Ki_Ts.X[i] = Inc;
    }
    if (Spd) {
        const float Inc = Cfg->Spd_Ki * Param->Spd_Ts;
        if (!isfinite(Cfg->Spd_Kp) || Cfg->Spd_Kp < 0 || !isfinite(Inc) || Cfg->Spd_Ki < 0)
            return false;
        Param->Spd_Ki_Ts = Inc;
    }
    return true;
}

/** @brief 以桥峰值电流和标称速度一步 10 r/min 为参考误差，限制比例项与一次积分之和。 */
bool PI_Tune_Valid(const Struct_Drive_Param *Param, uint16_t Axes, bool Spd)
{
    const Struct_Range Limit = Param->Cfg.Cur_Cmd_Cfg.Trq_Lim;
    if (Spd && (Param->Cfg.Spd_Kp + Param->Spd_Ki_Ts)*10.0f > fminf(Limit.High, -Limit.Low))
        return false;
    for (unsigned i = 0; i < PE_AXES; ++i) {
        if ((Axes & (1U << i)) && (Param->Gain.Kp.X[i] + Param->Gain.Ki_Ts.X[i]) *
            Param->Base.Cur_Peak_Max > Param->Cfg.Cur_PI_Volt_Max) return false;
    }
    return true;
}
