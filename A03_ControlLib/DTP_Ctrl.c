/* SPDX-License-Identifier: Apache-2.0 */
#include "DTP_Ctrl_Internal.h"
#include "PI_Reg_Internal.h"
#include <math.h>
#include <float.h>

#if FLT_RADIX != 2 || FLT_MANT_DIG != 24 || FLT_MAX_EXP != 128
#error "Requires binary32 float"
#endif

static bool finite_axes(const PeAxes *a)
{
    for (int i = 0; i < PE_AXES; ++i) if (!isfinite(a->x[i])) return false;
    return true;
}

bool pe_machine_valid(const PeMachine *m)
{
    if (!m || !m->pairs || !isfinite(m->flux) || !(m->flux > 0) ||
        !isfinite(m->resistance) || !(m->resistance > 0) || !finite_axes(&m->inductance))
        return false;
    for (int i = 0; i < PE_AXES; ++i) if (m->inductance.x[i] <= 0) return false;
    return true;
}

bool pe_bridge_valid(const PeBridge *b)
{
    return b && PWM_Bridge_Check(b, b->dc);
}

bool PWM_Bridge_Check(const PeBridge *b, float dc)
{
    return b->dc_min > 0 && dc > b->dc_min && isfinite(dc) &&
           b->peak > 0 && isfinite(b->peak) && b->reserve >= 0 && isfinite(b->reserve) &&
           b->duty.low >= 0 && b->duty.low < b->duty.high && b->duty.high <= 1;
}

static bool Dual_Axes_Calc(const PeDq pair[2], PeAxes *axes)
{
    const PeDq a = pair[0], b = pair[1];
    const PeAxes result = {{(a.d + b.d) * 0.5f, (a.q + b.q) * 0.5f,
                            (b.d - a.d) * 0.5f, (b.q - a.q) * 0.5f}};
    if (!finite_axes(&result)) return false;
    *axes = result;
    return true;
}

bool pe_dual_to_cmdm(const PeDq pair[2], PeAxes *axes)
{
    return pair && axes && Dual_Axes_Calc(pair, axes);
}

bool pe_cmdm_to_dual(const PeAxes *axes, PeDq pair[2])
{
    return axes && pair && Axes_Dual_Calc(axes, pair);
}

bool Axes_Dual_Calc(const PeAxes *axes, PeDq pair[2])
{
    const float *x = axes->x;
    const PeDq a = {x[PE_MD] - x[PE_DD], x[PE_MQ] - x[PE_DQ]};
    const PeDq b = {x[PE_MD] + x[PE_DD], x[PE_MQ] + x[PE_DQ]};
    if (!isfinite(a.d) || !isfinite(a.q) || !isfinite(b.d) || !isfinite(b.q)) return false;
    pair[0] = a;
    pair[1] = b;
    return true;
}

bool pe_phase_to_axes(const PePhases *phase, const float angle[2], PeAxes *axes)
{
    if (!phase || !angle || !axes) return false;
    const float sample[2] = {pe_angle_wrap(angle[0]), pe_angle_wrap(angle[1])};
    return isfinite(sample[0]) && isfinite(sample[1]) && Cur_Fbk_Calc(phase, sample, axes);
}

bool Cur_Fbk_Calc(const PePhases *phase, const float sample[2], PeAxes *axes)
{
    PeDq pair[2];
    for (int j = 0; j < 2; ++j) {
        const float *v = phase->x + 3*j;
        const float theta = sample[j];
        /* 保留直接相除的单精度舍入，避免改变坐标反馈。 */
        const float alpha = (2.0f*v[0] - v[1] - v[2]) / 3.0f;
        const float beta = (v[1] - v[2]) / PE_SQRT3_F;
        const float c = cosf(theta), s = sinf(theta);
        pair[j] = (PeDq){alpha*c + beta*s, beta*c - alpha*s};
    }
    return Dual_Axes_Calc(pair, axes);
}

bool pe_axes_to_phase(const PeAxes *axes, const float angle[2], PePhases *phase)
{
    if (!axes || !angle || !phase) return false;
    const float center[2] = {pe_angle_wrap(angle[0]), pe_angle_wrap(angle[1])};
    return isfinite(center[0]) && isfinite(center[1]) && Cur_Phase_Calc(axes, center, phase);
}

bool Cur_Phase_Calc(const PeAxes *axes, const float center[2], PePhases *phase)
{
    PeDq pair[2];
    PePhases result;
    if (!Axes_Dual_Calc(axes, pair)) return false;
    for (int j = 0; j < 2; ++j) {
        const float theta = center[j];
        const float c = cosf(theta), s = sinf(theta);
        const float alpha = pair[j].d*c - pair[j].q*s;
        const float beta = pair[j].d*s + pair[j].q*c;
        float *v = result.x + 3*j;
        v[0] = alpha;
        v[1] = (-alpha + PE_SQRT3_F*beta) * 0.5f;
        v[2] = (-alpha - PE_SQRT3_F*beta) * 0.5f;
        if (!isfinite(v[0]) || !isfinite(v[1]) || !isfinite(v[2])) return false;
    }
    *phase = result;
    return true;
}

bool pe_modulate(const PePhases *voltage, const PeBridge bridge[2], PeModulation *out)
{
    if (!voltage || !bridge || !out) return false;
    const float dc[2] = {bridge[0].dc, bridge[1].dc};
    return PWM_Mod_Check(voltage, bridge, dc, out);
}

bool PWM_Mod_Check(const PePhases *voltage, const PeBridge bridge[2],
                   const float dc[2], PeModulation *out)
{
    for (int j = 0; j < 2; ++j) if (!PWM_Bridge_Check(&bridge[j], dc[j])) return false;
    return pe_modulate_prepared(voltage, bridge, dc, out);
}

bool pe_modulate_prepared(const PePhases *voltage, const PeBridge bridge[2],
                          const float dc[2], PeModulation *out)
{
    /* 两桥跨度、首次比例和六路占空比在发布前全部赋值。 */
    PeModulation m;
    float center[2];
    m.scale = 1;
    m.limiting = 0;
    m.corrected = false;
    for (int j = 0; j < 2; ++j) {
        const PeBridge *b = &bridge[j];
        const float *v = voltage->x + 3*j;
        float high = v[0], low = v[0];
        for (int i = 0; i < 3; ++i) {
            if (!(fabsf(v[i]) <= FLT_MAX * 0.5f)) return false;
            if (v[i] > high) high = v[i];
            if (v[i] < low) low = v[i];
        }
        center[j] = (high + low) * 0.5f;
        m.span[j] = high - low;
        const float available = dc[j] * (b->duty.high - b->duty.low);
        if (available <= 0) return false;
        if (m.span[j] > available) {
            const float scale = available / m.span[j];
            if (scale < m.scale) m.limiting = 0;
            if (scale <= m.scale) {
                m.limiting |= (uint16_t)(1U << j);
                m.scale = scale;
            }
        }
    }
    m.first = m.scale;
    for (int pass = 0; pass < 2; ++pass) {
        if (!(m.scale > 0 && m.scale <= 1)) return false;
        bool retry = false;
        for (unsigned j = 0; j < 2; ++j) {
            const PeBridge *b = &bridge[j];
            const float mid = (b->duty.high + b->duty.low) * 0.5f;
            for (unsigned k = 0; k < 3; ++k) {
                const unsigned i = 3U*j + k;
                /* 按 binary32 先乘后除，任一相需要修正时两桥整组重算。 */
                const float scaled = m.scale * (voltage->x[i] - center[j]);
                const float duty = mid + scaled / dc[j];
                if (!(duty >= b->duty.low && duty <= b->duty.high)) {
                    if (pass || !isfinite(duty) || duty < nextafterf(b->duty.low, -1.0f) ||
                        duty > nextafterf(b->duty.high, 2.0f)) return false;
                    retry = true;
                }
                m.duty.x[i] = duty;
            }
        }
        if (!retry) {
            *out = m;
            return true;
        }
        m.corrected = true;
        m.scale = nextafterf(m.scale, 0);
    }
    return false;
}

static bool decouple(const PeMachine *m, const PeAxes *feedback, float omega, PeAxes *out)
{
    const float *l = m->inductance.x, *i = feedback->x;
    const PeAxes ff = {{-omega*l[PE_MQ]*i[PE_MQ], omega*(m->flux + l[PE_MD]*i[PE_MD]),
                        -omega*l[PE_DQ]*i[PE_DQ], omega*l[PE_DD]*i[PE_DD]}};
    if (!finite_axes(&ff)) return false;
    *out = ff;
    return true;
}

bool pe_decouple(const PeMachine *m, PeAxes feedback, float omega, PeAxes *out)
{
    return out && pe_machine_valid(m) && isfinite(omega) && decouple(m, &feedback, omega, out);
}

bool pe_current_step_ref(const PeMachine *m, const PeCurrentGains *g, const PeAxes *ref,
                         const PeAxes *feedback, float omega, const PeAxes *old, PeRegulation *out)
{
    if (!g || !ref || !feedback || !old || !out || !pe_machine_valid(m) ||
        !isfinite(omega) || !Cur_Gains_Check(g, old)) return false;
    return pe_current_prepared(m, g, ref, feedback, omega, old, out);
}

bool Cur_Gains_Check(const PeCurrentGains *g, const PeAxes *old)
{
    for (int i = 0; i < PE_AXES; ++i) {
        const PeRange r = g->voltage[i];
        if (!pe_in_range(0, r) || r.low == r.high || !isfinite(old->x[i]) ||
            !isfinite(g->kp.x[i]) || g->kp.x[i] < 0 ||
            !isfinite(g->ki_ts.x[i]) || g->ki_ts.x[i] < 0) return false;
    }
    return true;
}

bool pe_current_prepared(const PeMachine *m, const PeCurrentGains *g, const PeAxes *ref,
                         const PeAxes *feedback, float omega, const PeAxes *old, PeRegulation *out)
{
    PeRegulation result;
    result.limited = 0;
    if (g->decouple) {
        if (!decouple(m, feedback, omega, &result.feedforward)) return false;
    } else {
        static const PeAxes zero = {{0}};
        result.feedforward = zero;
    }
    for (int i = 0; i < PE_AXES; ++i) {
        const float e = ref->x[i] - feedback->x[i];
        const PeRange r = g->voltage[i];
        float u;
        if (!PI_Axis_Calc(e, g->kp.x[i], g->ki_ts.x[i], r.low, r.high, old->x[i],
                          &u, &result.next.x[i], &result.raw.x[i])) return false;
        if (result.raw.x[i] != u) result.limited |= (uint16_t)(1U << i);
        result.voltage.x[i] = u + result.feedforward.x[i];
    }
    if (g->decouple && !finite_axes(&result.voltage)) return false;
    *out = result;
    return true;
}

bool pe_current_step(const PeMachine *m, const PeCurrentGains *g, PeAxes ref,
                     PeAxes feedback, float omega, PeAxes old, PeRegulation *out)
{
    return pe_current_step_ref(m, g, &ref, &feedback, omega, &old, out);
}
