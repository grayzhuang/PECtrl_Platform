/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file DTP_PMSM_Cur_Cmd_Gen.c
 * @brief 双三相电机的转矩换算、四轴电流限幅与谐波注入。
 */

#include "DTP_PMSM_Ctrl_Internal.h"
#include <math.h>
#include <stddef.h>

/** @brief 分开检查固定约束与已启用的谐波项，未启用时跳过谐波速度上限。 */
bool Cur_Cmd_Cfg_Valid(const Struct_Cur_Cmd_Cfg *Cur_Cmd_Cfg)
{
    if (!Cur_Cmd_Cfg || !In_Range(0, Cur_Cmd_Cfg->Trq_Lim) ||
        !(Cur_Cmd_Cfg->Min_Dx <= 0) || !isfinite(Cur_Cmd_Cfg->Min_Dx) ||
        !(Cur_Cmd_Cfg->Trq_Factor_Min > 0) || !isfinite(Cur_Cmd_Cfg->Trq_Factor_Min) ||
        Cur_Cmd_Cfg->Harm_Cnt > PE_MAX_HARMONICS) return false;
    if (Cur_Cmd_Cfg->Harm_Cnt && (!(Cur_Cmd_Cfg->Harm_Omega_Elec_Max > 0) ||
        !isfinite(Cur_Cmd_Cfg->Harm_Omega_Elec_Max)))
        return false;
    for (int i = 0; i < Cur_Cmd_Cfg->Harm_Cnt; ++i) {
        const Struct_Harm Harm = Cur_Cmd_Cfg->Harm[i];
        if (!Harm.Order || !(Harm.Amplitude >= 0) || !isfinite(Harm.Amplitude) ||
            !isfinite(Harm.Theta_Offs))
            return false;
    }
    return true;
}

/**
 * @brief 计算指定共模直轴电流下的交轴转矩系数。
 *
 * @param[in]  Mtr  共差模基准下的电机参数
 * @param[in]  Dx   共模直轴电流，A
 *
 * @return 共模转矩系数，N·m/A。
 */
static float Trq_Factor(const Struct_Mtr *Mtr, float Dx)
{
    const float *Inductance = Mtr->Inductance.X;
    return 3.0f*Mtr->Np*(Mtr->Psif + (Inductance[PE_MD] - Inductance[PE_MQ])*Dx);
}

/** @brief 利用系数对直轴电流的线性关系，只在绑定阶段检查所需区间的端点。 */
bool Trq_Factor_Zero_Dx_Bind(const Struct_Mtr *Mtr, const Struct_Cur_Cmd_Cfg *Cur_Cmd_Cfg,
                             float Dx_Max, float *Trq_Factor_Zero_Dx)
{
    const float Factor = 3.0f*Mtr->Np*Mtr->Psif;
    if (!(Factor > Cur_Cmd_Cfg->Trq_Factor_Min) || !isfinite(Factor)) return false;
    /* 系数对直轴电流呈线性，凸极机只需在绑定时核对允许区间的两端。 */
    if (Dx_Max > 0 && Mtr->Inductance.X[PE_MD] != Mtr->Inductance.X[PE_MQ]) {
        const float At_Min = Trq_Factor(Mtr, fmaxf(Cur_Cmd_Cfg->Min_Dx, -Dx_Max));
        const float At_Max = Trq_Factor(Mtr, Dx_Max);
        if (!(At_Min > Cur_Cmd_Cfg->Trq_Factor_Min) || !isfinite(At_Min) ||
            !(At_Max > Cur_Cmd_Cfg->Trq_Factor_Min) || !isfinite(At_Max)) return false;
    }
    *Trq_Factor_Zero_Dx = Factor;
    return true;
}

/**
 * @brief 合并共模转矩和差模磁阻转矩。
 *
 * @param[in]  Mtr     共差模基准下的电机参数
 * @param[in]  Cur     共差模四轴电流，A
 * @param[in]  Factor  共模转矩系数，N·m/A
 *
 * @return 估算电磁转矩，N·m。
 */
static float Trq_Est_Core(const Struct_Mtr *Mtr, const Struct_Axes *Cur, float Factor)
{
    const float *Inductance = Mtr->Inductance.X;
    return Factor*Cur->X[PE_MQ] +
           3.0f*Mtr->Np*(Inductance[PE_DD] - Inductance[PE_DQ])*Cur->X[PE_DD]*Cur->X[PE_DQ];
}

/** @brief 先按共模直轴电流计算转矩系数，再叠加差模磁阻转矩。 */
float Trq_Est_Step(const Struct_Mtr *Mtr, Struct_Axes Cur)
{
    return Mtr_Valid(Mtr) ? Trq_Est_Core(Mtr, &Cur, Trq_Factor(Mtr, Cur.X[PE_MD])) : NAN;
}

/** @brief 核对输入域并绑定两桥较小峰值，限矩后保留原请求的降额证据。 */
bool Cur_Cmd_Gen_Range_Step(const Struct_Mtr *Mtr, const Struct_Cur_Cmd_Cfg *Cur_Cmd_Cfg, Struct_Range Trq_Lim,
                            const Struct_Bridge Bridge[2], float Omega_Elec, float Theta_Elec, float Trq,
                            const Struct_Dq *Direct, Struct_Cur_Point *Out)
{
    if (!Out || !Bridge || !isfinite(Omega_Elec) || !(fabsf(Theta_Elec) <= 128.0f*PE_TAU_F) ||
        !Mtr_Valid(Mtr) || !Cur_Cmd_Cfg_Valid(Cur_Cmd_Cfg) ||
        !(Trq_Lim.Low >= Cur_Cmd_Cfg->Trq_Lim.Low && Trq_Lim.Low <= 0 &&
          Trq_Lim.High >= 0 && Trq_Lim.High <= Cur_Cmd_Cfg->Trq_Lim.High)) return false;
    for (int j = 0; j < 2; ++j)
        if (!(Bridge[j].Cur_Peak_Max > 0 && Bridge[j].Cur_Peak_Max <= 1e18f)) return false;
    Struct_Base_Lim Base;
    Base.Cur_Peak_Max = fminf(Bridge[0].Cur_Peak_Max, Bridge[1].Cur_Peak_Max);
    if (Direct ? (!isfinite(Direct->Dx) || !isfinite(Direct->Qx)) : !isfinite(Trq)) return false;
    if (!Trq_Factor_Zero_Dx_Bind(Mtr, Cur_Cmd_Cfg, Direct ? Base.Cur_Peak_Max : 0,
                                 &Base.Trq_Factor_Zero_Dx)) return false;
    const float Target = Direct ? 0 : Trq;
    const float Limited = Target < Trq_Lim.Low ? Trq_Lim.Low : Target > Trq_Lim.High ? Trq_Lim.High : Target;
    Cur_Cmd_Gen_Prepared_Step(Mtr, Cur_Cmd_Cfg, Trq_Lim, Bridge, &Base,
                              Omega_Elec, Theta_Elec, Limited, Direct, Out);
    Out->is_Derated |= Limited != Target;
    return true;
}

/**
 * @brief 直给时优先保留受限直轴分量，转矩模式下用零直轴基波尝试差模注入。
 *
 * 所有谐波先累加到同一个候选。速度、角度、总转矩或任一绕组电流越界即回退到基波，
 * 因而撤销注入和基波降额可以分别发生。
 */
void Cur_Cmd_Gen_Prepared_Step(const Struct_Mtr *Mtr, const Struct_Cur_Cmd_Cfg *Cur_Cmd_Cfg,
                               Struct_Range Trq_Lim, const Struct_Bridge Bridge[2],
                               const Struct_Base_Lim *Base, float Omega_Elec, float Theta_Elec, float Trq,
                               const Struct_Dq *Direct, Struct_Cur_Point *Out)
{
    Struct_Cur_Point Point = {0};
    if (Direct) {
        const float Peak = Base->Cur_Peak_Max;
        const float Min_Dx = fmaxf(Cur_Cmd_Cfg->Min_Dx, -Peak);
        const float Dx = Direct->Dx < Min_Dx ? Min_Dx : Direct->Dx > Peak ? Peak : Direct->Dx;
        /* 直轴已限至 ±Peak，两因子非负，占满峰值时乘积为零。 */
        const float Qx_Max = sqrtf((Peak - Dx)*(Peak + Dx));
        float Qx = Direct->Qx < -Qx_Max ? -Qx_Max : Direct->Qx > Qx_Max ? Qx_Max : Direct->Qx;
        Point.Trq_Factor = Trq_Factor(Mtr, Dx);
        Point.Trq_Est = Point.Trq_Factor*Qx;
        if (Point.Trq_Est > Trq_Lim.High || Point.Trq_Est < Trq_Lim.Low) {
            Qx = (Point.Trq_Est > Trq_Lim.High ? Trq_Lim.High : Trq_Lim.Low)/Point.Trq_Factor;
            Point.Trq_Est = Point.Trq_Factor*Qx;
        }
        Point.Cur.X[PE_MD] = Dx;
        Point.Cur.X[PE_MQ] = Qx;
        Point.is_Derated = Dx != Direct->Dx || Qx != Direct->Qx;
    } else {
        /* 零直轴给定只受电流限幅。电压饱和由调节器和分桥调制处理。 */
        Point.Trq_Factor = Base->Trq_Factor_Zero_Dx;
        const float Demand = Trq/Point.Trq_Factor;
        const float Qx = Demand < -Base->Cur_Peak_Max ? -Base->Cur_Peak_Max :
                         Demand > Base->Cur_Peak_Max ? Base->Cur_Peak_Max : Demand;
        Point.Cur.X[PE_MQ] = Qx;
        Point.is_Derated = Qx != Demand;
        Point.Trq_Est = Point.is_Derated ? Point.Trq_Factor*Qx : Trq;
    }

    if (Cur_Cmd_Cfg->Harm_Cnt && !Direct) {
        /* 注入只修改候选副本。超出已验证的速度或电流、转矩范围时保留基波。 */
        Struct_Axes Sum = Point.Cur;
        bool is_OK = fabsf(Omega_Elec) <= Cur_Cmd_Cfg->Harm_Omega_Elec_Max;
        for (int N = 0; is_OK && N < Cur_Cmd_Cfg->Harm_Cnt; ++N) {
            const Struct_Harm Harm = Cur_Cmd_Cfg->Harm[N];
            const float Theta = Ang_Wrap(Harm.Order*Theta_Elec + Harm.Theta_Offs);
            if (!isfinite(Theta)) {
                is_OK = false;
                break;
            }
            Sum.X[PE_DD] += Harm.Amplitude*cosf(Theta);
            Sum.X[PE_DQ] += Harm.Amplitude*sinf(Theta);
        }
        Struct_Dq Pair[2];
        if (is_OK && Dual_Dq_iTransCmdm(&Sum, Pair)) {
            const float Est = Trq_Est_Core(Mtr, &Sum, Point.Trq_Factor);
            is_OK = Est >= Trq_Lim.Low && Est <= Trq_Lim.High;
            for (int j = 0; j < 2; ++j) {
                const float Dx = Pair[j].Dx, Qx = Pair[j].Qx;
                is_OK &= Dx >= Cur_Cmd_Cfg->Min_Dx && Dx*Dx + Qx*Qx <= Bridge[j].Cur_Peak_Max*Bridge[j].Cur_Peak_Max;
            }
            if (is_OK) {
                Point.Cur = Sum;
                Point.Trq_Est = Est;
            }
        } else is_OK = false;
        Point.is_Injection_Removed = !is_OK;
    }
    *Out = Point;
}
