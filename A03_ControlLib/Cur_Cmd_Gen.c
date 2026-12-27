/* SPDX-License-Identifier: Apache-2.0 */
#include "DTP_Ctrl_Internal.h"
#include <math.h>
#include <float.h>
#include <stddef.h>

static bool search_valid(const PeSearch *s, float *lowest)
{
    if (!pe_in_range(0, s->torque) || !(s->min_d <= 0) || !isfinite(s->min_d) ||
        !(s->min_factor > 0) || !isfinite(s->min_factor) ||
        !s->count || s->count > PE_MAX_POINTS || s->points[0] != 0 ||
        !s->weakening_start || s->weakening_start > s->count ||
        s->harmonic_count > PE_MAX_HARMONICS) return false;
    *lowest = 0;
    for (int i = 1; i < s->count; ++i) {
        const float d = s->points[i];
        if (!(d >= s->min_d && d <= 0)) return false;
        if (d < *lowest) *lowest = d;
    }
    if (s->harmonic_count && (!(s->harmonic_speed > 0) || !isfinite(s->harmonic_speed)))
        return false;
    for (int i = 0; i < s->harmonic_count; ++i) {
        const PeHarmonic h = s->harmonics[i];
        if (!h.order || !(h.amplitude >= 0) || !isfinite(h.amplitude) ||
            !isfinite(h.phase))
            return false;
    }
    return true;
}

bool pe_search_valid(const PeSearch *s)
{
    float lowest;
    return s && search_valid(s, &lowest);
}

static float torque_factor(const PeMachine *m, float d)
{
    const float *l = m->inductance.x;
    return 3.0f*m->pairs*(m->flux + (l[PE_MD] - l[PE_MQ])*d);
}

bool PeSearch_Bind(const PeMachine *m, const PeSearch *s, float *first)
{
    float k = 0;
    for (unsigned i = 0; i < s->count; ++i) {
        const float factor = torque_factor(m, s->points[i]);
        if (!(factor > s->min_factor) || !isfinite(factor)) return false;
        if (!i) k = factor;
    }
    *first = k;
    return true;
}

static float estimate_torque(const PeMachine *m, const PeAxes *i, float factor)
{
    const float *l = m->inductance.x;
    return factor*i->x[PE_MQ] +
           3.0f*m->pairs*(l[PE_DD] - l[PE_DQ])*i->x[PE_DD]*i->x[PE_DQ];
}

float pe_torque_estimate(const PeMachine *m, PeAxes i)
{
    return pe_machine_valid(m) ? estimate_torque(m, &i, torque_factor(m, i.x[PE_MD])) : NAN;
}

/* 功率桥可用圆内的稳态基波。求交后仍用原模型回代。 */
static bool feasible(const PeMachine *m, float w, float d, float q, float imax, float umax)
{
    const float ud = m->resistance*d - w*m->inductance.x[PE_MQ]*q;
    const float uq = m->resistance*q + w*(m->flux + m->inductance.x[PE_MD]*d);
    return d*d + q*q <= imax*imax && ud*ud + uq*uq <= umax*umax;
}

static bool project_q(const PeMachine *m, float w, float d, float demand,
                      float imax, float umax, float *result)
{
    const float a = -w*m->inductance.x[PE_MQ], b = m->resistance*d;
    const float c = m->resistance, f = w*(m->flux + m->inductance.x[PE_MD]*d);
    const float aa = a*a + c*c, ab = a*b + c*f, cc = b*b + f*f - umax*umax;
    const float disc = ab*ab - aa*cc;
    if (!isfinite(disc) || disc < 0 || aa < FLT_MIN || fabsf(d) > imax) return false;
    const float radius = sqrtf(imax*imax - d*d);
    const float root = sqrtf(disc);
    const float low = fmaxf(fmaxf(-radius, fminf(0, demand)), (-ab - root)/aa);
    const float high = fminf(fminf(radius, fmaxf(0, demand)), (-ab + root)/aa);
    if (low > high) return false;
    float q = demand >= 0 ? high : low;
    /* 需求点已不可行。只有不同的点需要回代。 */
    if (q == demand || !feasible(m, w, d, q, imax, umax)) {
        if (low == high) return false;
        q = nextafterf(q, demand >= 0 ? low : high);
        if (!feasible(m, w, d, q, imax, umax)) return false;
    }
    *result = q;
    return true;
}

static bool select_base(const PeMachine *m, const PeSearch *s, float w, float torque,
                        float imax, float umax, const PeBaseLimits *base, PePoint *point)
{
    float best_error = FLT_MAX, best_norm = FLT_MAX;
    bool found = false;
    for (int n = 0; n < s->count; ++n) {
        const float d = s->points[n];
        const float k = !n && base ? base->first_factor : torque_factor(m, d);
        const float demand = torque/k;
        if (!isfinite(demand)) return false;
        float q = demand;
        if (!feasible(m, w, d, q, imax, umax) &&
            (!s->derate || !project_q(m, w, d, demand, imax, umax, &q))) continue;
        /* 唯一候选已可行，首点不属于弱磁扩展，无需比较误差与范数。 */
        if (s->count == 1) {
            point->current.x[PE_MD] = d;
            point->current.x[PE_MQ] = q;
            point->factor = k;
            point->derated = q != demand;
            return true;
        }
        const float error = q == demand ? 0 : fabsf(torque - k*q);
        const float norm = d*d + q*q;
        if (error < best_error || (error == best_error && norm < best_norm)) {
            point->current.x[PE_MD] = d;
            point->current.x[PE_MQ] = q;
            point->factor = k;
            point->weakening = n >= s->weakening_start;
            point->derated = q != demand;
            best_error = error;
            best_norm = norm;
            found = true;
        }
    }
    return found;
}

static bool Cur_Cmd_Check(const PeMachine *m, const PeSearch *s, const PeRange *subset,
                          const PeBridge bridge[2], const float Dc_Bus_Volt_Meas[2],
                          float w, float angle, float torque, const PeDq *direct, PePoint *out)
{
    float lowest;
    if (!out || !s || !bridge || !Dc_Bus_Volt_Meas || !isfinite(w) ||
        !(fabsf(angle) <= 128.0f*PE_TAU_F) || !pe_machine_valid(m) || !search_valid(s, &lowest)) return false;
    const PeRange limits = subset ? *subset : s->torque;
    if (subset && !(limits.low >= s->torque.low && limits.low <= 0 &&
                    limits.high >= 0 && limits.high <= s->torque.high)) return false;
    if (!direct) {
        if (!(torque >= limits.low && torque <= limits.high)) return false;
        /* 分母为 d 的仿射函数。扫描表域时已有实际最小 d，最大 d 是首点零。 */
        const float first = torque_factor(m, 0);
        if (!(first > s->min_factor) || !isfinite(first)) return false;
        if (lowest < 0) {
            const float last = torque_factor(m, lowest);
            if (!(last > s->min_factor) || !isfinite(last)) return false;
        }
    }
    for (int j = 0; j < 2; ++j)
        if (!PWM_Bridge_Check(&bridge[j], Dc_Bus_Volt_Meas[j]) || bridge[j].peak > 1e18f) return false;
    return pe_command_prepared(m, s, limits, bridge, NULL, Dc_Bus_Volt_Meas, w, angle, torque, direct, out);
}

bool pe_current_command(const PeMachine *m, const PeSearch *s,
                        const PeBridge bridge[2], const float Dc_Bus_Volt_Meas[2],
                        float w, float angle, float torque, const PeDq *direct, PePoint *out)
{
    return Cur_Cmd_Check(m, s, NULL, bridge, Dc_Bus_Volt_Meas, w, angle, torque, direct, out);
}

bool pe_current_command_in_range(const PeMachine *m, const PeSearch *s, PeRange limits,
                                 const PeBridge bridge[2], const float Dc_Bus_Volt_Meas[2],
                                 float w, float angle, float torque, const PeDq *direct, PePoint *out)
{
    return Cur_Cmd_Check(m, s, &limits, bridge, Dc_Bus_Volt_Meas, w, angle, torque, direct, out);
}

bool pe_command_prepared(const PeMachine *m, const PeSearch *s, PeRange limits,
                         const PeBridge bridge[2], const PeBaseLimits *base, const float Dc_Bus_Volt_Meas[2],
                         float w, float angle, float torque, const PeDq *direct, PePoint *out)
{
    const float imax = base ? base->peak :
        (bridge[0].peak < bridge[1].peak ? bridge[0].peak : bridge[1].peak);
    float umax = FLT_MAX;
    for (int j = 0; j < 2; ++j) {
        const PeBridge *b = &bridge[j];
        const float width = base ? base->duty[j].width : b->duty.high - b->duty.low;
        const float u = Dc_Bus_Volt_Meas[j]*width*PE_INV_SQRT3_F - b->reserve;
        if (!(u > 0 && u <= 1e18f)) return false;
        if (u < umax) umax = u;
    }
    /* 选点只写主模，差模在叠加谐波前保持零初值。 */
    PePoint point = {0};
    if (direct) {
        if (!(direct->d >= s->min_d) || !feasible(m, w, direct->d, direct->q, imax, umax))
            return false;
        point.current.x[PE_MD] = direct->d;
        point.current.x[PE_MQ] = direct->q;
        point.factor = torque_factor(m, direct->d);
        if (!(point.factor > s->min_factor) || !isfinite(point.factor)) return false;
    } else if (!select_base(m, s, w, torque, imax, umax, base, &point)) return false;

    point.estimate = estimate_torque(m, &point.current, point.factor);
    if (!(point.estimate >= limits.low && point.estimate <= limits.high)) return false;
    if (s->harmonic_count && !direct) {
        if (fabsf(w) > s->harmonic_speed) return false;
        PeAxes sum = point.current;
        for (int n = 0; n < s->harmonic_count; ++n) {
            const PeHarmonic h = s->harmonics[n];
            const float theta = pe_angle_wrap(h.order*angle + h.phase);
            if (!isfinite(theta)) return false;
            sum.x[PE_DD] += h.amplitude*cosf(theta);
            sum.x[PE_DQ] += h.amplitude*sinf(theta);
        }
        PeDq pair[2];
        const float estimate = estimate_torque(m, &sum, point.factor);
        if (!Axes_Dual_Calc(&sum, pair) || !isfinite(estimate)) return false;
        bool ok = estimate >= limits.low && estimate <= limits.high;
        for (int j = 0; j < 2; ++j) {
            const float d = pair[j].d, q = pair[j].q;
            ok &= d >= s->min_d && d*d + q*q <= bridge[j].peak*bridge[j].peak;
        }
        if (ok) {
            point.current = sum;
            point.estimate = estimate;
        } else point.injection_removed = true;
    }
    *out = point;
    return true;
}
