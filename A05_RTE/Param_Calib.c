/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file Param_Calib.c
 * @brief 在线标定请求冻结、后台参数构建及发布准备。
 */

#include "Drive_RTE.h"
#include <math.h>

/** @brief 先校验实例与权限，同号同动作且基准匹配时复用回执，新请求写完载荷再发布状态。 */
Enum_Param_Calib_Status Param_Calib_Req(Struct_Drive_RTE *RTE, Struct_Param_Calib Param_Calib)
{
    if (!RTE || !RTE->is_Init || !Param_Calib.is_Authorized || !Param_Calib.ID || Param_Calib.Inst != RTE->Drive.Inst)
        return PE_DENIED;
    Struct_Param_Calib_State *Param_Calib_State = &RTE->Param_Calib;
    if (Param_Calib.ID == Param_Calib_State->ID)
        return Param_Calib.Base == Param_Calib_State->Base &&
               Param_Calib.e_Action == Param_Calib_State->Req.e_Action ? Param_Calib_State->e_Status : PE_DENIED;
    if (Param_Calib_State->e_Status == PE_QUEUED ||
        Param_Calib_State->e_Status == PE_READY || Param_Calib.ID < Param_Calib_State->ID ||
        Param_Calib.Base != RTE->Active.Ver)
        return PE_DENIED;
    if (Param_Calib.e_Action == PE_APPLY && (RTE->Drive.e_Mode != PE_STANDBY || RTE->Drive.Flt_Latched ||
                                 !RTE->PWM.is_Inhibit_Cmd)) return PE_DENIED;
    Param_Calib_State->ID = Param_Calib.ID;
    Param_Calib_State->Base = Param_Calib.Base;
    Param_Calib_State->Req = Param_Calib;
    Param_Calib_State->e_Status = PE_QUEUED;
    return PE_QUEUED;
}

/** @brief 检查斜率请求的电阻和四轴增益字段是否均为零。 */
static bool Spd_Rate_Only(const Struct_Param_Calib *Param_Calib)
{
    if (Param_Calib->Rs != 0) return false;
    for (unsigned i = 0; i < PE_AXES; ++i) if (Param_Calib->Kp.X[i] != 0) return false;
    return true;
}

/**
 * @brief 在后台写完候选再发布回执，构建期间 ISR 继续读取旧版。
 *
 * 速度斜率按速度任务周期换算为单次增量。发布 PE_READY 后仍须通过帧准入复核，
 * 仅在速度任务到期时切换，不补算前面的控制拍。
 */
Enum_Param_Calib_Status Param_Calib_Idle_Step(Struct_Drive_RTE *RTE)
{
    Struct_Param_Calib_State *Param_Calib_State = &RTE->Param_Calib;
    const Struct_Param_Calib *Param_Calib = &Param_Calib_State->Req;
    const Struct_Drive_Param *Active = &RTE->Active;
    Enum_Param_Calib_Status e_Result = PE_DENIED;
    /* QUEUED 独占请求槽。直到采用或终态，活动基准和请求内容均冻结。 */
    switch (Param_Calib->e_Action) {
    case PE_SAVE:
        e_Result = PE_UNSUPPORTED;
        break;
    case PE_DISCARD:
        Param_Calib_State->Pending = *Active;
        e_Result = PE_IDLE;
        break;
    case PE_DEFAULTS:
    case PE_EDIT: {
        Param_Calib_State->Pending.Derived_Ver = 0;
        if (Param_Calib->e_Action == PE_EDIT) {
            if (!isfinite(Param_Calib->Rs) || Param_Calib->Rs <= 0) break;
            for (unsigned i = 0; i < PE_AXES; ++i)
                if (!isfinite(Param_Calib->Kp.X[i]) || Param_Calib->Kp.X[i] < 0) goto finish;
            Param_Calib_State->Pending = *Active;
            Param_Calib_State->Pending.Mtr.Rs = Param_Calib->Rs;
            Param_Calib_State->Pending.Cfg.Kp = Param_Calib->Kp;
        } else {
            Param_Calib_State->Pending = *Active;
            Param_Calib_State->Pending.Mtr.Rs = Mtr_Param_Find(Active->Cfg.e_Mtr)->Rs;
            Param_Calib_State->Pending.Cfg.Kp = Product_Cfg_Default().Kp;
        }
        Param_Calib_State->Pending.Gain.Kp = Param_Calib_State->Pending.Cfg.Kp;
        e_Result = PE_IDLE;
        break;
    }
    case PE_APPLY:
        if (Param_Calib->Base == UINT32_MAX || RTE->Drive.Flt_Latched || RTE->Drive.e_Mode != PE_STANDBY ||
            !RTE->PWM.is_Inhibit_Cmd || Param_Calib_State->Pending.Ver != Param_Calib->Base ||
            Param_Calib_State->Pending.Derived_Ver != Param_Calib->Base) break;
        /* 草稿中的电阻与四轴比例增益已完成校验和派生。 */
        Param_Calib_State->Pending.Ver = Param_Calib_State->Pending.Derived_Ver = Param_Calib->Base + 1U;
        e_Result = PE_READY;
        break;
    case PE_SPEED_RATE: {
        if (Param_Calib->Base == UINT32_MAX || RTE->Drive.Flt_Latched || RTE->Drive.e_Mode != PE_RUN ||
            RTE->Drive.e_Src != PE_SPEED || !Spd_Rate_Only(Param_Calib) ||
            !(Param_Calib->Spd_Rate > 0 && Param_Calib->Spd_Rate <= Active->Cfg.Spd_Rate)) break;
        /* 旧斜率的步长已有限，收紧只可能下溢。 */
        const float Inc = Param_Calib->Spd_Rate*Active->Spd_Ts;
        if (Inc == 0) break;
        Param_Calib_State->Pending = *Active;
        Param_Calib_State->Pending.Cfg.Spd_Rate = Param_Calib->Spd_Rate;
        Param_Calib_State->Pending.Spd_Inc = Inc;
        Param_Calib_State->Pending.Ver = Param_Calib_State->Pending.Derived_Ver = Param_Calib->Base + 1U;
        e_Result = PE_READY;
        break;
    }
    default:
        break;
    }
finish:
    Param_Calib_State->e_Status = e_Result;
    return e_Result;
}

/** @brief 复用请求回执，仅在返回 PE_QUEUED 时同步处理请求槽。 */
Enum_Param_Calib_Status Param_Calib_Step(Struct_Drive_RTE *RTE, Struct_Param_Calib Param_Calib)
{
    const Enum_Param_Calib_Status e_Result = Param_Calib_Req(RTE, Param_Calib);
    return e_Result == PE_QUEUED ? Param_Calib_Idle_Step(RTE) : e_Result;
}
