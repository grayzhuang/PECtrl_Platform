/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file DTP_PMSM_Ctrl.c
 * @brief 双三相坐标变换、四轴电压解耦与电流 PI 调节。
 */

#include "DTP_PMSM_Ctrl_Internal.h"
#include "Common/Regulator/PI_Reg_Internal.h"
#include <math.h>
#include <float.h>

#if FLT_RADIX != 2 || FLT_MANT_DIG != 24 || FLT_MAX_EXP != 128
#error "Requires binary32 float"
#endif

typedef struct { float Cos, Sin; } Struct_Rotation;

/** @brief 判断共模和差模的四个分量是否均为有限值。 */
static bool Axes_Finite(const Struct_Axes *Axes)
{
    return isfinite(Axes->X[PE_MD]) && isfinite(Axes->X[PE_MQ]) &&
           isfinite(Axes->X[PE_DD]) && isfinite(Axes->X[PE_DQ]);
}

/** @brief 先检查极对数、电阻和磁链，再逐轴排除非正或非有限电感。 */
bool Mtr_Valid(const Struct_Mtr *Mtr)
{
    if (!Mtr || !Mtr->Np || !isfinite(Mtr->Psif) || !(Mtr->Psif > 0) ||
        !isfinite(Mtr->Rs) || !(Mtr->Rs > 0))
        return false;
    for (int i = 0; i < PE_AXES; ++i)
        if (!(Mtr->Inductance.X[i] > 0 && Mtr->Inductance.X[i] <= FLT_MAX)) return false;
    return true;
}

/** @brief 按归一化占空比检查严格有序的上下限，允许端点取 0 和 1。 */
bool Bridge_Valid(const Struct_Bridge *Bridge)
{
    return Bridge && Bridge->Cur_Peak_Max > 0 && isfinite(Bridge->Cur_Peak_Max) &&
           Bridge->Duty.Low >= 0 && Bridge->Duty.Low < Bridge->Duty.High && Bridge->Duty.High <= 1;
}

/**
 * @brief 取两组 dq 分量的半和作为共模，取 UVW 减 ABC 的半差作为差模。
 *
 * @param[in]   Pair  按 ABC、UVW 排列的两组 dq 分量
 * @param[out]  Axes  共模 d、q 与差模 d、q 分量，与对应相分量同单位
 *
 * @return 四轴结果均有限并已写出时为 true。
 */
static bool Dual_Dq_TransCmdm(const Struct_Dq Pair[2], Struct_Axes *Axes)
{
    const Struct_Dq Dq_A = Pair[0], Dq_B = Pair[1];
    const Struct_Axes Result = {{(Dq_A.Dx + Dq_B.Dx) * 0.5f, (Dq_A.Qx + Dq_B.Qx) * 0.5f,
                            (Dq_B.Dx - Dq_A.Dx) * 0.5f, (Dq_B.Qx - Dq_A.Qx) * 0.5f}};
    if (!Axes_Finite(&Result)) return false;
    *Axes = Result;
    return true;
}

/** @brief 在独立入口核对地址，四轴结果由共用变换内核整组写出。 */
bool TransCmdm(const Struct_Dq Pair[2], Struct_Axes *Axes)
{
    return Pair && Axes && Dual_Dq_TransCmdm(Pair, Axes);
}

/** @brief 在独立入口核对地址，再复用双绕组 dq 重建内核。 */
bool iTransCmdm(const Struct_Axes *Axes, Struct_Dq Pair[2])
{
    return Axes && Pair && Dual_Dq_iTransCmdm(Axes, Pair);
}

/** @brief 用共模减差模得到 ABC，用共模加差模得到 UVW，全部有限才写出。 */
bool Dual_Dq_iTransCmdm(const Struct_Axes *Axes, Struct_Dq Pair[2])
{
    const float *X = Axes->X;
    const Struct_Dq Dq_A = {X[PE_MD] - X[PE_DD], X[PE_MQ] - X[PE_DQ]};
    const Struct_Dq Dq_B = {X[PE_MD] + X[PE_DD], X[PE_MQ] + X[PE_DQ]};
    if (!isfinite(Dq_A.Dx) || !isfinite(Dq_A.Qx) || !isfinite(Dq_B.Dx) || !isfinite(Dq_B.Qx)) return false;
    Pair[0] = Dq_A;
    Pair[1] = Dq_B;
    return true;
}

/**
 * @brief 计算两组变换的正余弦系数，共用基准角时按绕组相移推算第二组。
 *
 * @param[in]   Theta_Elec  扣除对应绕组相移后的两组电角，rad
 * @param[in]   is_Shared   两组是否共用基准角并按固定 30° 相移换算
 * @param[out]  Pair        两组绕组的正余弦系数
 */
static inline void Phs_Trig(const float Theta_Elec[2], bool is_Shared, Struct_Rotation Pair[2])
{
    const float Cos = cosf(Theta_Elec[0]), Sin = sinf(Theta_Elec[0]);
    Pair[0].Cos = Cos;
    Pair[0].Sin = Sin;
    if (is_Shared) {
        /* UVW 相轴超前 30°，其 Park 角等于 ABC 角减去 30°。 */
        const float Cos_30 = PE_SQRT3_F*0.5f;
        Pair[1].Cos = Cos*Cos_30 + Sin*0.5f;
        Pair[1].Sin = Sin*Cos_30 - Cos*0.5f;
    } else {
        Pair[1].Cos = cosf(Theta_Elec[1]);
        Pair[1].Sin = sinf(Theta_Elec[1]);
    }
}

/** @brief 逐组回绕输入电角后走独立角度路径，不假定两组同时采样。 */
bool Phs_To_Axes(const Struct_Phs *Phs, const float Theta_Elec[2], Struct_Axes *Axes)
{
    if (!Phs || !Theta_Elec || !Axes) return false;
    const float Sample[2] = {Ang_Wrap(Theta_Elec[0]), Ang_Wrap(Theta_Elec[1])};
    return isfinite(Sample[0]) && isfinite(Sample[1]) && Phs_To_Axes_Prepared(Phs, Sample, false, Axes);
}

/** @brief 分组等幅投影并按各自采样角旋转，去掉零序后再合成共差模反馈。 */
bool Phs_To_Axes_Prepared(const Struct_Phs *Phs, const float Theta_Sample[2], bool is_Shared, Struct_Axes *Axes)
{
    Struct_Dq Pair[2];
    Struct_Rotation Rotation[2];
    Phs_Trig(Theta_Sample, is_Shared, Rotation);
    for (int j = 0; j < 2; ++j) {
        const float *Phs_Value = Phs->X + 3*j;
        const float Alpha = (2.0f*Phs_Value[0] - Phs_Value[1] - Phs_Value[2]) * PE_INV_3_F;
        const float Beta = (Phs_Value[1] - Phs_Value[2]) * PE_INV_SQRT3_F;
        const float Cos = Rotation[j].Cos, Sin = Rotation[j].Sin;
        Pair[j] = (Struct_Dq){Alpha*Cos + Beta*Sin, Beta*Cos - Alpha*Sin};
    }
    return Dual_Dq_TransCmdm(Pair, Axes);
}

/** @brief 在局部缓冲区完成逆变换，确认六个相值均有限后再写出。 */
bool Axes_To_Phs(const Struct_Axes *Axes, const float Theta_Elec[2], Struct_Phs *Phs)
{
    if (!Axes || !Theta_Elec || !Phs) return false;
    const float Center[2] = {Ang_Wrap(Theta_Elec[0]), Ang_Wrap(Theta_Elec[1])};
    Struct_Phs Result;
    if (!isfinite(Center[0]) || !isfinite(Center[1]) || !Axes_To_Phs_Prepared(Axes, Center, false, &Result))
        return false;
    for (int i = 0; i < 6; ++i) if (!isfinite(Result.X[i])) return false;
    *Phs = Result;
    return true;
}

/** @brief 先恢复双绕组 dq 分量，再按各自的作用中心角重建三相量。 */
bool Axes_To_Phs_Prepared(const Struct_Axes *Axes, const float Theta_Center[2], bool is_Shared, Struct_Phs *Phs)
{
    Struct_Dq Pair[2];
    if (!Dual_Dq_iTransCmdm(Axes, Pair)) return false;
    Struct_Rotation Rotation[2];
    Phs_Trig(Theta_Center, is_Shared, Rotation);
    for (int j = 0; j < 2; ++j) {
        const float Cos = Rotation[j].Cos, Sin = Rotation[j].Sin;
        const float Alpha = Pair[j].Dx*Cos - Pair[j].Qx*Sin;
        const float Beta = Pair[j].Dx*Sin + Pair[j].Qx*Cos;
        float *Phs_Value = Phs->X + 3*j;
        Phs_Value[0] = Alpha;
        Phs_Value[1] = (-Alpha + PE_SQRT3_F*Beta) * 0.5f;
        Phs_Value[2] = (-Alpha - PE_SQRT3_F*Beta) * 0.5f;
    }
    return true;
}

/**
 * @brief 计算四轴交叉耦合和永磁磁链对应的前馈电压。
 *
 * @param[in]   Mtr         共差模基准下的电机参数
 * @param[in]   Fbk         四轴电流反馈，A
 * @param[in]   Omega_Elec  电角速度，rad/s
 * @param[out]  Out         共差模四轴解耦电压，V
 *
 * @return 四轴前馈均有限时为 true。
 */
static bool Cur_Decouple_Core(const Struct_Mtr *Mtr, const Struct_Axes *Fbk, float Omega_Elec, Struct_Axes *Out)
{
    const float *Inductance = Mtr->Inductance.X, *Cur = Fbk->X;
    Out->X[PE_MD] = -Omega_Elec*Inductance[PE_MQ]*Cur[PE_MQ];
    Out->X[PE_MQ] = Omega_Elec*(Mtr->Psif + Inductance[PE_MD]*Cur[PE_MD]);
    Out->X[PE_DD] = -Omega_Elec*Inductance[PE_DQ]*Cur[PE_DQ];
    Out->X[PE_DQ] = Omega_Elec*Inductance[PE_DD]*Cur[PE_DD];
    return Axes_Finite(Out);
}

/** @brief 校验电机、反馈和电角速度，仅在四轴前馈均有效时复制结果。 */
bool Cur_Decouple_Step(const Struct_Mtr *Mtr, Struct_Axes Fbk, float Omega_Elec, Struct_Axes *Out)
{
    Struct_Axes Ff;
    if (!Out || !Mtr_Valid(Mtr) || !isfinite(Omega_Elec) || !Cur_Decouple_Core(Mtr, &Fbk, Omega_Elec, &Ff))
        return false;
    *Out = Ff;
    return true;
}

/** @brief 在独立入口检查地址、增益和拍初积分，把输出提交交给分阶段入口。 */
bool Cur_Ctrl_By_Ref_Step(const Struct_Mtr *Mtr, const Struct_Cur_Gain *Gain, const Struct_Axes *Ref,
                          const Struct_Axes *Fbk, float Omega_Elec, const Struct_Axes *Integral_Old,
                          Struct_Cur_Reg *Out)
{
    if (!Gain || !Ref || !Fbk || !Integral_Old || !Out || !Mtr_Valid(Mtr) ||
        !isfinite(Omega_Elec) || !Cur_Gain_Valid(Gain, Integral_Old)) return false;
    return Cur_Ctrl_Staged_Step(Mtr, Gain, Ref, Fbk, Omega_Elec, Integral_Old, Out);
}

/** @brief 用局部结果隔离逐轴写入，避免失败时将部分候选交给调用方。 */
bool Cur_Ctrl_Staged_Step(const Struct_Mtr *Mtr, const Struct_Cur_Gain *Gain, const Struct_Axes *Ref,
                          const Struct_Axes *Fbk, float Omega_Elec, const Struct_Axes *Integral_Old,
                          Struct_Cur_Reg *Out)
{
    Struct_Cur_Reg Result;
    if (!Cur_Ctrl_Prepared_Step(Mtr, Gain, Ref, Fbk, Omega_Elec, Integral_Old, &Result)) return false;
    *Out = Result;
    return true;
}

/** @brief 逐轴核对含零且非退化的电压区间、增益和积分初值。 */
bool Cur_Gain_Valid(const Struct_Cur_Gain *Gain, const Struct_Axes *Integral_Old)
{
    for (int i = 0; i < PE_AXES; ++i) {
        const Struct_Range Range = Gain->Volt[i];
        if (!In_Range(0, Range) || Range.Low == Range.High || !isfinite(Integral_Old->X[i]) ||
            !isfinite(Gain->Kp.X[i]) || Gain->Kp.X[i] < 0 ||
            !isfinite(Gain->Ki_Ts.X[i]) || Gain->Ki_Ts.X[i] < 0) return false;
    }
    return true;
}

/** @brief 逐轴比较限幅前后的 PI 电压形成掩码，再叠加前馈，积分仅写入候选区。 */
bool Cur_Ctrl_Prepared_Step(const Struct_Mtr *Mtr, const Struct_Cur_Gain *Gain, const Struct_Axes *Ref,
                            const Struct_Axes *Fbk, float Omega_Elec, const Struct_Axes *Integral_Old,
                            Struct_Cur_Reg *Out)
{
    Out->PI_Lim_Mask = 0;
    if (Gain->is_Decouple) {
        if (!Cur_Decouple_Core(Mtr, Fbk, Omega_Elec, &Out->Volt_Ff)) return false;
    } else {
        static const Struct_Axes Zero = {{0}};
        Out->Volt_Ff = Zero;
    }
    for (int i = 0; i < PE_AXES; ++i) {
        const float Err = Ref->X[i] - Fbk->X[i];
        const Struct_Range Range = Gain->Volt[i];
        float Volt;
        if (!PI_Axis_Step(Err, Gain->Kp.X[i], Gain->Ki_Ts.X[i], Range.Low, Range.High, Integral_Old->X[i],
                          &Volt, &Out->Integral_Cand.X[i], &Out->Volt_PI_Pre_Sat.X[i])) return false;
        if (Out->Volt_PI_Pre_Sat.X[i] != Volt) Out->PI_Lim_Mask |= (uint16_t)(1U << i);
        Out->Volt_Cmd.X[i] = Volt + Out->Volt_Ff.X[i];
    }
    return !Gain->is_Decouple || Axes_Finite(&Out->Volt_Cmd);
}
