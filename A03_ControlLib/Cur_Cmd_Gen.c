/* SPDX-License-Identifier: Apache-2.0 */
#include "DTP_Ctrl_Internal.h"
#include <math.h>
#include <stddef.h>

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

static float Trq_Factor(const Struct_Mtr *Mtr, float Dx)
{
    const float *Inductance = Mtr->Inductance.X;
    return 3.0f*Mtr->Np*(Mtr->Psif + (Inductance[PE_MD] - Inductance[PE_MQ])*Dx);
}

bool Trq_Factor_Zero_Dx_Bind(const Struct_Mtr *Mtr, const Struct_Cur_Cmd_Cfg *Cur_Cmd_Cfg, float *Trq_Factor_Zero_Dx)
{
    const float Factor = 3.0f*Mtr->Np*Mtr->Psif;
    if (!(Factor > Cur_Cmd_Cfg->Trq_Factor_Min) || !isfinite(Factor)) return false;
    *Trq_Factor_Zero_Dx = Factor;
    return true;
}

static float Trq_Est_Core(const Struct_Mtr *Mtr, const Struct_Axes *Cur, float Factor)
{
    const float *Inductance = Mtr->Inductance.X;
    return Factor*Cur->X[PE_MQ] +
           3.0f*Mtr->Np*(Inductance[PE_DD] - Inductance[PE_DQ])*Cur->X[PE_DD]*Cur->X[PE_DQ];
}

float Trq_Est_Step(const Struct_Mtr *Mtr, Struct_Axes Cur)
{
    return Mtr_Valid(Mtr) ? Trq_Est_Core(Mtr, &Cur, Trq_Factor(Mtr, Cur.X[PE_MD])) : NAN;
}

bool Cur_Cmd_Gen_Step(const Struct_Mtr *Mtr, const Struct_Cur_Cmd_Cfg *Cur_Cmd_Cfg,
                      const Struct_Bridge Bridge[2], float Omega_Elec, float Theta_Elec, float Trq,
                      const Struct_Dq *Direct, Struct_Cur_Point *Out)
{
    return Cur_Cmd_Cfg && Cur_Cmd_Gen_Range_Step(Mtr, Cur_Cmd_Cfg,
           Cur_Cmd_Cfg->Trq_Lim, Bridge, Omega_Elec, Theta_Elec, Trq, Direct, Out);
}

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
    if (!Direct && (!(Trq >= Trq_Lim.Low && Trq <= Trq_Lim.High) ||
                    !Trq_Factor_Zero_Dx_Bind(Mtr, Cur_Cmd_Cfg, &Base.Trq_Factor_Zero_Dx))) return false;
    return Cur_Cmd_Gen_Prepared_Step(Mtr, Cur_Cmd_Cfg, Trq_Lim,
           Bridge, &Base, Omega_Elec, Theta_Elec, Trq, Direct, Out);
}

bool Cur_Cmd_Gen_Prepared_Step(const Struct_Mtr *Mtr, const Struct_Cur_Cmd_Cfg *Cur_Cmd_Cfg,
                               Struct_Range Trq_Lim, const Struct_Bridge Bridge[2],
                               const Struct_Base_Lim *Base, float Omega_Elec, float Theta_Elec, float Trq,
                               const Struct_Dq *Direct, Struct_Cur_Point *Out)
{
    Struct_Cur_Point Point = {0};
    if (Direct) {
        /* 授权直给不改写外来电流。核对退磁界、两桥峰值和本拍限矩。 */
        const float Dx = Direct->Dx, Qx = Direct->Qx;
        if (!(Dx >= Cur_Cmd_Cfg->Min_Dx && Dx*Dx + Qx*Qx <= Base->Cur_Peak_Max*Base->Cur_Peak_Max)) return false;
        Point.Cur.X[PE_MD] = Dx;
        Point.Cur.X[PE_MQ] = Qx;
        Point.Trq_Factor = Trq_Factor(Mtr, Dx);
        if (!(Point.Trq_Factor > Cur_Cmd_Cfg->Trq_Factor_Min) || !isfinite(Point.Trq_Factor)) return false;
        Point.Trq_Est = Point.Trq_Factor*Qx;
        if (!(Point.Trq_Est >= Trq_Lim.Low && Point.Trq_Est <= Trq_Lim.High)) return false;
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
    return true;
}
