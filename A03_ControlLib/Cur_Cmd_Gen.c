/* SPDX-License-Identifier: Apache-2.0 */
#include "DTP_Ctrl_Internal.h"
#include <math.h>
#include <float.h>

static bool search_valid(const PeSearch *s, PeRange limits)
{
    if (!pe_in_range(0, limits) || !(s->min_d <= 0) || !isfinite(s->min_d) ||
        !(s->min_factor > 0) || !isfinite(s->min_factor) ||
        !s->count || s->count > PE_MAX_POINTS || s->points[0] != 0 ||
        !s->weakening_start || s->weakening_start > s->count ||
        s->harmonic_count > PE_MAX_HARMONICS) return false;
    for (int i = 0; i < s->count; ++i)
        if (!pe_in_range(s->points[i], (PeRange){s->min_d, 0})) return false;
    for (int i = 0; i < s->harmonic_count; ++i) {
        const PeHarmonic h = s->harmonics[i];
        if (!h.order || !(h.amplitude >= 0) || !isfinite(h.amplitude) ||
            !isfinite(h.phase) || !(s->harmonic_speed > 0) || !isfinite(s->harmonic_speed))
            return false;
    }
    return true;
}

bool pe_search_valid(const PeSearch *s)
{
    return s && search_valid(s, s->torque);
}

static float torque_factor(const PeMachine *m, float d)
{
    const float *l = m->inductance.x;
    return 3.0f*m->pairs*(m->flux + (l[PE_MD] - l[PE_MQ])*d);
}

static float estimate_torque(const PeMachine *m, const PeAxes *i)
{
    const float *l = m->inductance.x;
    return torque_factor(m, i->x[PE_MD])*i->x[PE_MQ] +
           3.0f*m->pairs*(l[PE_DD] - l[PE_DQ])*i->x[PE_DD]*i->x[PE_DQ];
}

float pe_torque_estimate(const PeMachine *m, PeAxes i)
{
    return pe_machine_valid(m) ? estimate_torque(m, &i) : NAN;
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
    const float low = fmaxf(fmaxf(-radius, fminf(0, demand)), (-ab - sqrtf(disc))/aa);
    const float high = fminf(fminf(radius, fmaxf(0, demand)), (-ab + sqrtf(disc))/aa);
    if (low > high) return false;
    float q = demand >= 0 ? high : low;
    /* 根落在边界外时，只尝试向交集内部退一个浮点步长。 */
    if (!feasible(m, w, d, q, imax, umax)) q = nextafterf(q, demand >= 0 ? low : high);
    *result = q;
    return feasible(m, w, d, q, imax, umax);
}

static bool select_base(const PeMachine *m, const PeSearch *s, float w, float torque,
                        float imax, float umax, PePoint *point)
{
    float best_error = FLT_MAX, best_norm = FLT_MAX;
    bool found = false;
    for (int n = 0; n < s->count; ++n) {
        const float d = s->points[n], k = torque_factor(m, d);
        if (!isfinite(k) || k <= s->min_factor) return false;
        const float demand = torque/k;
        if (!isfinite(demand)) return false;
        float q = demand;
        if (!feasible(m, w, d, q, imax, umax) &&
            (!s->derate || !project_q(m, w, d, demand, imax, umax, &q))) continue;
        const float error = q == demand ? 0 : fabsf(torque - k*q);
        const float norm = d*d + q*q;
        if (error < best_error || (error == best_error && norm < best_norm)) {
            point->current = (PeAxes){{d, q, 0, 0}};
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

bool pe_current_command(const PeMachine *m, const PeSearch *s, const PeBridge bridge[2],
                        float w, float angle, float torque, const PeDq *direct, PePoint *out)
{
    return s && pe_current_command_in_range(m, s, s->torque, bridge, w, angle, torque, direct, out);
}

bool pe_current_command_in_range(const PeMachine *m, const PeSearch *s, PeRange limits,
                                 const PeBridge bridge[2], float w, float angle, float torque,
                                 const PeDq *direct, PePoint *out)
{
    if (!out || !s || !bridge || !isfinite(w) || !isfinite(pe_angle_wrap(angle))) return false;
    const float dc[2] = {bridge[0].dc, bridge[1].dc};
    return Cur_Cmd_Check(m, s, limits, bridge, dc, w, angle, torque, direct, out);
}

bool Cur_Cmd_Check(const PeMachine *m, const PeSearch *s, PeRange limits,
                   const PeBridge bridge[2], const float dc[2], float w, float angle,
                   float torque, const PeDq *direct, PePoint *out)
{
    if (!pe_machine_valid(m) || !search_valid(s, limits) ||
        !(limits.low >= s->torque.low && limits.high <= s->torque.high) ||
        (!direct && !pe_in_range(torque, limits))) return false;
    for (int j = 0; j < 2; ++j)
        if (!PWM_Bridge_Check(&bridge[j], dc[j]) || bridge[j].peak > 1e18f) return false;
    return pe_command_prepared(m, s, limits, bridge, dc, w, angle, torque, direct, out);
}

bool pe_command_prepared(const PeMachine *m, const PeSearch *s, PeRange limits,
                         const PeBridge bridge[2], const float dc[2], float w, float angle,
                         float torque, const PeDq *direct, PePoint *out)
{
    float imax = FLT_MAX, umax = FLT_MAX;
    for (int j = 0; j < 2; ++j) {
        const PeBridge *b = &bridge[j];
        const float u = dc[j]*(b->duty.high - b->duty.low)*PE_INV_SQRT3_F - b->reserve;
        if (!(u > 0 && u <= 1e18f)) return false;
        umax = fminf(umax, u);
        imax = fminf(imax, b->peak);
    }
    PePoint point = {0};
    if (direct) {
        if (!(direct->d >= s->min_d) || !feasible(m, w, direct->d, direct->q, imax, umax))
            return false;
        point.current = (PeAxes){{direct->d, direct->q, 0, 0}};
        point.factor = torque_factor(m, direct->d);
        if (!(point.factor > s->min_factor) || !isfinite(point.factor)) return false;
    } else if (!select_base(m, s, w, torque, imax, umax, &point)) return false;

    point.estimate = estimate_torque(m, &point.current);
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
        const float estimate = estimate_torque(m, &sum);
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
