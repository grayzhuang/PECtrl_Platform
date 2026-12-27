/* SPDX-License-Identifier: Apache-2.0 */
#include "DTP_Ctrl_Internal.h"
#include <math.h>
#include <float.h>
#include <stddef.h>

static bool Search_Table_Valid(const Struct_Cur_Search *Search, float *Lowest)
{
    if (!In_Range(0, Search->Trq) || !(Search->Min_Dx <= 0) || !isfinite(Search->Min_Dx) ||
        !(Search->Min_Factor > 0) || !isfinite(Search->Min_Factor) ||
        !Search->Cnt || Search->Cnt > PE_MAX_POINTS || Search->Points[0] != 0 ||
        !Search->Weakening_Start || Search->Weakening_Start > Search->Cnt ||
        Search->Harm_Cnt > PE_MAX_HARMONICS) return false;
    *Lowest = 0;
    for (int i = 1; i < Search->Cnt; ++i) {
        const float Dx = Search->Points[i];
        if (!(Dx >= Search->Min_Dx && Dx <= 0)) return false;
        if (Dx < *Lowest) *Lowest = Dx;
    }
    if (Search->Harm_Cnt && (!(Search->Harm_Spd > 0) || !isfinite(Search->Harm_Spd)))
        return false;
    for (int i = 0; i < Search->Harm_Cnt; ++i) {
        const Struct_Harm Harm = Search->Harm[i];
        if (!Harm.Order || !(Harm.Amplitude >= 0) || !isfinite(Harm.Amplitude) ||
            !isfinite(Harm.Phs))
            return false;
    }
    return true;
}

bool Search_Valid(const Struct_Cur_Search *Search)
{
    float Lowest;
    return Search && Search_Table_Valid(Search, &Lowest);
}

static float Trq_Factor(const Struct_Mtr *Mtr, float Dx)
{
    const float *Inductance = Mtr->Inductance.X;
    return 3.0f*Mtr->Np*(Mtr->Psif + (Inductance[PE_MD] - Inductance[PE_MQ])*Dx);
}

bool Search_Bind(const Struct_Mtr *Mtr, const Struct_Cur_Search *Search, float *First)
{
    float First_Factor = 0;
    for (unsigned i = 0; i < Search->Cnt; ++i) {
        const float Factor = Trq_Factor(Mtr, Search->Points[i]);
        if (!(Factor > Search->Min_Factor) || !isfinite(Factor)) return false;
        if (!i) First_Factor = Factor;
    }
    *First = First_Factor;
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

/* 功率桥可用圆内的稳态基波。求交后仍用原模型回代。 */
static bool Cur_Feasible(const Struct_Mtr *Mtr, float Omega, float Dx, float Qx, float Cur_Max,
                         float Volt_Max)
{
    const float Ud = Mtr->Rs*Dx - Omega*Mtr->Inductance.X[PE_MQ]*Qx;
    const float Uq = Mtr->Rs*Qx + Omega*(Mtr->Psif + Mtr->Inductance.X[PE_MD]*Dx);
    return Dx*Dx + Qx*Qx <= Cur_Max*Cur_Max && Ud*Ud + Uq*Uq <= Volt_Max*Volt_Max;
}

static bool Qx_Project(const Struct_Mtr *Mtr, float Omega, float Dx, float Demand, float Cur_Max,
                       float Volt_Max, float *Result)
{
    const float A = -Omega*Mtr->Inductance.X[PE_MQ], B = Mtr->Rs*Dx;
    const float C = Mtr->Rs, F = Omega*(Mtr->Psif + Mtr->Inductance.X[PE_MD]*Dx);
    const float Aa = A*A + C*C, Ab = A*B + C*F, Cc = B*B + F*F - Volt_Max*Volt_Max;
    const float Disc = Ab*Ab - Aa*Cc;
    if (!isfinite(Disc) || Disc < 0 || Aa < FLT_MIN || fabsf(Dx) > Cur_Max) return false;
    const float Radius = sqrtf(Cur_Max*Cur_Max - Dx*Dx);
    const float Root = sqrtf(Disc);
    const float Low = fmaxf(fmaxf(-Radius, fminf(0, Demand)), (-Ab - Root)/Aa);
    const float High = fminf(fminf(Radius, fmaxf(0, Demand)), (-Ab + Root)/Aa);
    if (Low > High) return false;
    float Qx = Demand >= 0 ? High : Low;
    /* 需求点已不可行。只有不同的点需要回代。 */
    if (Qx == Demand || !Cur_Feasible(Mtr, Omega, Dx, Qx, Cur_Max, Volt_Max)) {
        if (Low == High) return false;
        Qx = nextafterf(Qx, Demand >= 0 ? Low : High);
        if (!Cur_Feasible(Mtr, Omega, Dx, Qx, Cur_Max, Volt_Max)) return false;
    }
    *Result = Qx;
    return true;
}

static bool Base_Point_Select(const Struct_Mtr *Mtr, const Struct_Cur_Search *Search, float Omega,
                              float Trq, float Cur_Max, float Volt_Max, const Struct_Base_Lim *Base,
                              Struct_Cur_Point *Point)
{
    float Best_Err = FLT_MAX, Best_Norm = FLT_MAX;
    bool is_Found = false;
    for (int N = 0; N < Search->Cnt; ++N) {
        const float Dx = Search->Points[N];
        const float Factor = !N && Base ? Base->First_Factor : Trq_Factor(Mtr, Dx);
        const float Demand = Trq/Factor;
        if (!isfinite(Demand)) return false;
        float Qx = Demand;
        if (!Cur_Feasible(Mtr, Omega, Dx, Qx, Cur_Max, Volt_Max) &&
            (!Search->is_Derate || !Qx_Project(Mtr, Omega, Dx, Demand, Cur_Max, Volt_Max, &Qx))) continue;
        /* 唯一候选已可行，首点不属于弱磁扩展，无需比较误差与范数。 */
        if (Search->Cnt == 1) {
            Point->Cur.X[PE_MD] = Dx;
            Point->Cur.X[PE_MQ] = Qx;
            Point->Factor = Factor;
            Point->is_Derated = Qx != Demand;
            return true;
        }
        const float Err = Qx == Demand ? 0 : fabsf(Trq - Factor*Qx);
        const float Norm = Dx*Dx + Qx*Qx;
        if (Err < Best_Err || (Err == Best_Err && Norm < Best_Norm)) {
            Point->Cur.X[PE_MD] = Dx;
            Point->Cur.X[PE_MQ] = Qx;
            Point->Factor = Factor;
            Point->is_Weakening = N >= Search->Weakening_Start;
            Point->is_Derated = Qx != Demand;
            Best_Err = Err;
            Best_Norm = Norm;
            is_Found = true;
        }
    }
    return is_Found;
}

static bool Cur_Cmd_Search_Step(const Struct_Mtr *Mtr, const Struct_Cur_Search *Search,
                                const Struct_Range *Subset, const Struct_Bridge Bridge[2],
                                const float Dc_Bus_Volt_Meas[2], float Omega, float Ang, float Trq,
                                const Struct_Dq *Direct, Struct_Cur_Point *Out)
{
    float Lowest;
    if (!Out || !Search || !Bridge || !Dc_Bus_Volt_Meas || !isfinite(Omega) ||
        !(fabsf(Ang) <= 128.0f*PE_TAU_F) || !Mtr_Valid(Mtr) || !Search_Table_Valid(Search, &Lowest)) return false;
    const Struct_Range Trq_Lim = Subset ? *Subset : Search->Trq;
    if (Subset && !(Trq_Lim.Low >= Search->Trq.Low && Trq_Lim.Low <= 0 &&
                    Trq_Lim.High >= 0 && Trq_Lim.High <= Search->Trq.High)) return false;
    if (!Direct) {
        if (!(Trq >= Trq_Lim.Low && Trq <= Trq_Lim.High)) return false;
        /* 分母为 d 的仿射函数。扫描表域时已有实际最小 d，最大 d 是首点零。 */
        const float First = Trq_Factor(Mtr, 0);
        if (!(First > Search->Min_Factor) || !isfinite(First)) return false;
        if (Lowest < 0) {
            const float Last = Trq_Factor(Mtr, Lowest);
            if (!(Last > Search->Min_Factor) || !isfinite(Last)) return false;
        }
    }
    for (int j = 0; j < 2; ++j)
        if (!PWM_Bridge_Valid(&Bridge[j], Dc_Bus_Volt_Meas[j]) || Bridge[j].Peak > 1e18f) return false;
    return Cur_Cmd_Gen_Prepared_Step(Mtr, Search, Trq_Lim, Bridge, NULL, Dc_Bus_Volt_Meas, Omega, Ang, Trq, Direct, Out);
}

bool Cur_Cmd_Gen_Step(const Struct_Mtr *Mtr, const Struct_Cur_Search *Search,
                      const Struct_Bridge Bridge[2], const float Dc_Bus_Volt_Meas[2], float Omega,
                      float Ang, float Trq, const Struct_Dq *Direct, Struct_Cur_Point *Out)
{
    return Cur_Cmd_Search_Step(Mtr, Search, NULL, Bridge, Dc_Bus_Volt_Meas, Omega, Ang, Trq, Direct, Out);
}

bool Cur_Cmd_Gen_Range_Step(const Struct_Mtr *Mtr, const Struct_Cur_Search *Search, Struct_Range Trq_Lim,
                            const Struct_Bridge Bridge[2], const float Dc_Bus_Volt_Meas[2], float Omega,
                            float Ang, float Trq, const Struct_Dq *Direct, Struct_Cur_Point *Out)
{
    return Cur_Cmd_Search_Step(Mtr, Search, &Trq_Lim, Bridge, Dc_Bus_Volt_Meas, Omega, Ang, Trq, Direct, Out);
}

bool Cur_Cmd_Gen_Prepared_Step(const Struct_Mtr *Mtr, const Struct_Cur_Search *Search,
                               Struct_Range Trq_Lim, const Struct_Bridge Bridge[2],
                               const Struct_Base_Lim *Base, const float Dc_Bus_Volt_Meas[2], float Omega,
                               float Ang, float Trq, const Struct_Dq *Direct, Struct_Cur_Point *Out)
{
    const float Cur_Max = Base ? Base->Peak :
        (Bridge[0].Peak < Bridge[1].Peak ? Bridge[0].Peak : Bridge[1].Peak);
    float Volt_Max = FLT_MAX;
    for (int j = 0; j < 2; ++j) {
        const Struct_Bridge *Wdg_Bridge = &Bridge[j];
        const float Width = Base ? Base->Duty[j].Width : Wdg_Bridge->Duty.High - Wdg_Bridge->Duty.Low;
        const float U = Dc_Bus_Volt_Meas[j]*Width*PE_INV_SQRT3_F - Wdg_Bridge->Reserve;
        if (!(U > 0 && U <= 1e18f)) return false;
        if (U < Volt_Max) Volt_Max = U;
    }
    /* 选点只写主模，差模在叠加谐波前保持零初值。 */
    Struct_Cur_Point Point = {0};
    if (Direct) {
        if (!(Direct->Dx >= Search->Min_Dx) || !Cur_Feasible(Mtr, Omega, Direct->Dx, Direct->Qx, Cur_Max, Volt_Max))
            return false;
        Point.Cur.X[PE_MD] = Direct->Dx;
        Point.Cur.X[PE_MQ] = Direct->Qx;
        Point.Factor = Trq_Factor(Mtr, Direct->Dx);
        if (!(Point.Factor > Search->Min_Factor) || !isfinite(Point.Factor)) return false;
    } else if (!Base_Point_Select(Mtr, Search, Omega, Trq, Cur_Max, Volt_Max, Base, &Point)) return false;

    Point.Est = Trq_Est_Core(Mtr, &Point.Cur, Point.Factor);
    if (!(Point.Est >= Trq_Lim.Low && Point.Est <= Trq_Lim.High)) return false;
    if (Search->Harm_Cnt && !Direct) {
        if (fabsf(Omega) > Search->Harm_Spd) return false;
        Struct_Axes Sum = Point.Cur;
        for (int N = 0; N < Search->Harm_Cnt; ++N) {
            const Struct_Harm Harm = Search->Harm[N];
            const float Theta = Ang_Wrap(Harm.Order*Ang + Harm.Phs);
            if (!isfinite(Theta)) return false;
            Sum.X[PE_DD] += Harm.Amplitude*cosf(Theta);
            Sum.X[PE_DQ] += Harm.Amplitude*sinf(Theta);
        }
        Struct_Dq Pair[2];
        const float Est = Trq_Est_Core(Mtr, &Sum, Point.Factor);
        if (!Dual_Dq_iTransCmdm(&Sum, Pair) || !isfinite(Est)) return false;
        bool is_OK = Est >= Trq_Lim.Low && Est <= Trq_Lim.High;
        for (int j = 0; j < 2; ++j) {
            const float Dx = Pair[j].Dx, Qx = Pair[j].Qx;
            is_OK &= Dx >= Search->Min_Dx && Dx*Dx + Qx*Qx <= Bridge[j].Peak*Bridge[j].Peak;
        }
        if (is_OK) {
            Point.Cur = Sum;
            Point.Est = Est;
        } else Point.is_Injection_Removed = true;
    }
    *Out = Point;
    return true;
}
