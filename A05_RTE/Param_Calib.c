/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file Param_Calib.c
 * @brief 在线标定请求冻结、后台参数构建及发布准备。
 */

#include "Drive_RTE_Internal.h"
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
        Param_Calib.Base != Param_Active_Get(RTE)->Ver)
        return PE_DENIED;
    if (Param_Calib.e_Action == PE_APPLY &&
        (RTE->Drive.e_Mode != PE_STANDBY || RTE->Drive.Flt_Latched || !RTE->PWM.is_Inhibit_Cmd))
        return PE_DENIED;
    if (Param_Calib.e_Action == PE_PI_TUNE || Param_Calib.e_Action == PE_SPEED_RATE) {
        /* 入态时刻先于模式读取。准备期间即使同源重新运行，出口也不能采用旧请求。 */
        const volatile Struct_Drive_State *Drive = &RTE->Drive;
        Param_Calib_State->Run_Time = Drive->Entered_Time;
        Param_Calib_State->Owner = Drive->Owner;
        Param_Calib_State->e_Src = Drive->e_Src;
        if (Drive->e_Mode != PE_RUN) return PE_DENIED;
    }
    Param_Calib_State->Cancel = 0;
    Param_Calib_State->Reason = PE_TUNE_OK;
    Param_Calib_State->ID = Param_Calib.ID;
    Param_Calib_State->Base = Param_Calib.Base;
    Param_Calib_State->Req = Param_Calib;
    Param_Calib_State->e_Status = PE_QUEUED;
    return PE_QUEUED;
}

/** @brief 保留旧的无掩码斜率请求，拒绝夹带电阻、增益和未登记的位。 */
static bool Spd_Rate_Only(const Struct_Param_Calib *Req)
{
    if ((Req->Field_Mask && Req->Field_Mask != PE_TUNE_SPD_RATE) ||
        Req->Rs != 0 || Req->Spd_Kp != 0 || Req->Spd_Ki != 0) return false;
    for (unsigned i = 0; i < PE_AXES; ++i)
        if (Req->Kp.X[i] != 0 || Req->Ki.X[i] != 0) return false;
    return true;
}

/**
 * @brief 将请求选中的原始字段写入后台独占的工作区，复用产品层的离散化规则。
 *
 * @param[in,out] Pending 最新活动组的副本，型号和周期固定
 * @param[in]     Req     冻结的基础参数，未选择的字段无效
 * @param[in]     Mask    按动作核准的字段掩码
 * @return 参数、单拍步长和调参范围均有效时为真，失败由调用方作废草稿。
 */
static bool Tune_Prepare(Struct_Drive_Param *Pending, const Struct_Param_Calib *Req, uint16_t Mask)
{
    Struct_Drive_Cfg *Cfg = &Pending->Cfg;
    Struct_Param_Calib Restored;
    if (Req->e_Action == PE_DEFAULTS) {
        const Struct_Drive_Cfg Def = Product_Cfg_Default();
        Restored.Kp = Def.Kp;
        Restored.Ki = Def.Ki;
        Restored.Spd_Kp = Def.Spd_Kp;
        Restored.Spd_Ki = Def.Spd_Ki;
        Restored.Spd_Rate = Def.Spd_Rate;
        Restored.Rs = (Mask & PE_TUNE_RS) ? Mtr_Param_Find(Cfg->e_Mtr)->Rs : 0;
        Req = &Restored;
    }
    if (Mask & PE_TUNE_RS) {
        if (!isfinite(Req->Rs) || Req->Rs <= 0) return false;
        Pending->Mtr.Rs = Req->Rs;
    }
    if (Mask & PE_TUNE_SPD_RATE) {
        Cfg->Spd_Rate = Req->Spd_Rate;
        Pending->Spd_Inc = Cfg->Spd_Rate * Pending->Spd_Ts;
        if (!isfinite(Pending->Spd_Inc) || !(Pending->Spd_Inc > 0)) return false;
    }
    if (Mask & PE_TUNE_SPD_KP) Cfg->Spd_Kp = Req->Spd_Kp;
    if (Mask & PE_TUNE_SPD_KI) Cfg->Spd_Ki = Req->Spd_Ki;
    for (unsigned i = 0; i < PE_AXES; ++i) {
        if (Mask & (1U << i)) Cfg->Kp.X[i] = Req->Kp.X[i];
        if (Mask & (16U << i)) Cfg->Ki.X[i] = Req->Ki.X[i];
    }
    const uint16_t Axes = (Mask | (Mask >> 4)) & PE_TUNE_CUR_KP;
    const bool Spd = (Mask & PE_TUNE_SPD) != 0;
    return PI_Param_Prepare(Pending, Axes, Spd) && PI_Tune_Valid(Pending, Axes, Spd);
}

/** @brief 单写者在非活动区构建；先写字段和迁移量，再发布状态。停机 APPLY 只复用有效草稿。 */
Enum_Param_Calib_Status Param_Calib_Idle_Step(Struct_Drive_RTE *RTE)
{
    Struct_Param_Calib_State *State = &RTE->Param_Calib;
    const Struct_Param_Calib *Req = &State->Req;
    const uint16_t Idx = RTE->Param_Bank.Active_Idx;
    const Struct_Drive_Param *Active = &RTE->Param_Bank.Param[Idx];
    Struct_Drive_Param *Pending = Param_Pending_Get(RTE, Idx);
    const bool PI = Req->e_Action == PE_PI_TUNE;
    Enum_Param_Calib_Status Result = PE_DENIED;
    Enum_Tune_Reason Reason = PE_TUNE_BAD_FIELD;
    uint16_t Mask = Req->Field_Mask;
    switch (Req->e_Action) {
    case PE_SAVE:
        Result = PE_UNSUPPORTED;
        break;
    case PE_DISCARD:
        *Pending = *Active;
        Result = PE_IDLE;
        break;
    case PE_APPLY:
        Reason = PE_TUNE_BAD_MODE;
        if (RTE->Drive.Flt_Latched || RTE->Drive.e_Mode != PE_STANDBY || !RTE->PWM.is_Inhibit_Cmd) break;
        Reason = PE_TUNE_BAD_VER;
        if (Pending->Ver != Req->Base || Pending->Derived_Ver != Req->Base) break;
        Result = PE_READY;
        break;
    case PE_SPEED_RATE: {
        if (!Spd_Rate_Only(Req)) break;
        Reason = PE_TUNE_BAD_MODE;
        if (RTE->Drive.Flt_Latched || RTE->Drive.e_Mode != PE_RUN || RTE->Drive.e_Src != PE_SPEED) break;
        Reason = PE_TUNE_BAD_VALUE;
        if (!(Req->Spd_Rate > 0 && Req->Spd_Rate <= Active->Cfg.Spd_Rate)) break;
        /* 已有斜率有限，收紧只能下溢。失败不得留下版本有效、步长为零的草稿。 */
        const float Inc = Req->Spd_Rate * Active->Spd_Ts;
        if (Inc == 0) break;
        *Pending = *Active;
        Pending->Cfg.Spd_Rate = Req->Spd_Rate;
        Pending->Spd_Inc = Inc;
        Result = PE_READY;
        break;
    }
    case PE_DEFAULTS:
    case PE_EDIT:
    case PE_PI_TUNE:
        Pending->Derived_Ver = 0;
        if (PI) {
            if (!Mask || (Mask & ~PE_TUNE_PI) || Req->Rs != 0 || Req->Spd_Rate != 0) break;
            Reason = PE_TUNE_BAD_MODE;
            if (RTE->Drive.Flt_Latched || RTE->Drive.e_Mode != PE_RUN ||
                ((Mask & PE_TUNE_SPD) && State->e_Src != PE_SPEED)) break;
        } else {
            if (!Mask) Mask = PE_TUNE_RS | PE_TUNE_CUR_KP;
            if (Mask & ~PE_TUNE_ALL) break;
        }
        *Pending = *Active;
        if (!Tune_Prepare(Pending, Req, Mask)) {
            Pending->Derived_Ver = 0;
            Reason = PE_TUNE_BAD_VALUE;
            break;
        }
        if (!PI) {
            Result = PE_IDLE;
            break;
        }
        for (unsigned i = 0; i < PE_AXES; ++i)
            State->Delta_Kp.X[i] = Pending->Gain.Kp.X[i] - Active->Gain.Kp.X[i];
        State->Delta_Spd_Kp = Pending->Cfg.Spd_Kp - Active->Cfg.Spd_Kp;
        Result = PE_READY;
        break;
    default:
        break;
    }
    if (Result == PE_READY) {
        if (Req->Base == UINT32_MAX) {
            Result = PE_DENIED;
            Reason = PE_TUNE_BAD_VER;
        } else Pending->Ver = Pending->Derived_Ver = Req->Base + 1U;
    }
    State->Reason = Result == PE_DENIED ? Reason : PE_TUNE_OK;
    State->e_Status = Result;
    return Result;
}

/** @brief 复用请求回执，仅在返回 PE_QUEUED 时同步处理请求槽。 */
Enum_Param_Calib_Status Param_Calib_Step(Struct_Drive_RTE *RTE, Struct_Param_Calib Param_Calib)
{
    const Enum_Param_Calib_Status e_Result = Param_Calib_Req(RTE, Param_Calib);
    return e_Result == PE_QUEUED ? Param_Calib_Idle_Step(RTE) : e_Result;
}
