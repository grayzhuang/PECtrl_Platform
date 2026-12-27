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
        !isfinite(m->resistance) || !(m->resistance > 0))
        return false;
    for (int i = 0; i < PE_AXES; ++i)
        if (!(m->inductance.x[i] > 0 && m->inductance.x[i] <= FLT_MAX)) return false;
    return true;
}

bool pe_bridge_valid(const PeBridge *b)
{
    return b && b->peak > 0 && isfinite(b->peak) && b->reserve >= 0 && isfinite(b->reserve) &&
           b->duty.low >= 0 && b->duty.low < b->duty.high && b->duty.high <= 1;
}

bool PWM_Bridge_Check(const PeBridge *b, float Vdc)
{
    return pe_bridge_valid(b) && isfinite(Vdc);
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
        const float alpha = (2.0f*v[0] - v[1] - v[2]) * PE_INV_3_F;
        const float beta = (v[1] - v[2]) * PE_INV_SQRT3_F;
        const float c = cosf(theta), s = sinf(theta);
        pair[j] = (PeDq){alpha*c + beta*s, beta*c - alpha*s};
    }
    return Dual_Axes_Calc(pair, axes);
}

bool pe_axes_to_phase(const PeAxes *axes, const float angle[2], PePhases *phase)
{
    if (!axes || !angle || !phase) return false;
    const float center[2] = {pe_angle_wrap(angle[0]), pe_angle_wrap(angle[1])};
    PePhases result;
    if (!isfinite(center[0]) || !isfinite(center[1]) || !Cur_Phase_Calc(axes, center, &result))
        return false;
    for (int i = 0; i < 6; ++i) if (!isfinite(result.x[i])) return false;
    *phase = result;
    return true;
}

bool Cur_Phase_Calc(const PeAxes *axes, const float center[2], PePhases *phase)
{
    PeDq pair[2];
    if (!Axes_Dual_Calc(axes, pair)) return false;
    for (int j = 0; j < 2; ++j) {
        const float theta = center[j];
        const float c = cosf(theta), s = sinf(theta);
        const float alpha = pair[j].d*c - pair[j].q*s;
        const float beta = pair[j].d*s + pair[j].q*c;
        float *v = phase->x + 3*j;
        v[0] = alpha;
        v[1] = (-alpha + PE_SQRT3_F*beta) * 0.5f;
        v[2] = (-alpha - PE_SQRT3_F*beta) * 0.5f;
    }
    return true;
}

bool pe_modulate(const PePhases *voltage, const PeBridge bridge[2],
                 const float Dc_Bus_Volt_Meas[2], float Vdc_Mod_Min, PeModulation *out)
{
    if (!voltage || !bridge || !Dc_Bus_Volt_Meas || !out) return false;
    return PWM_Mod_Check(voltage, bridge, Dc_Bus_Volt_Meas, Vdc_Mod_Min, out);
}

bool PWM_Mod_Check(const PePhases *voltage, const PeBridge bridge[2],
                   const float Dc_Bus_Volt_Meas[2], float Vdc_Mod_Min, PeModulation *out)
{
    if (!(Vdc_Mod_Min > 0 && isfinite(Vdc_Mod_Min))) return false;
    for (int j = 0; j < 2; ++j)
        if (!PWM_Bridge_Check(&bridge[j], Dc_Bus_Volt_Meas[j])) return false;
    return pe_modulate_prepared(voltage, bridge, Dc_Bus_Volt_Meas, Vdc_Mod_Min, out);
}

static bool PWM_3Ph_Calc(const float v[3], float Vdc, float Vdc_Mod_Min, PeRange duty_range,
                         float duty[3], float *span, float *scale, bool *limited, bool *corrected)
{
    float high = v[0], low = v[0];
    for (int i = 0; i < 3; ++i) {
        if (!(fabsf(v[i]) <= FLT_MAX * 0.5f)) return false;
        if (v[i] > high) high = v[i];
        if (v[i] < low) low = v[i];
    }
    const float center = (high + low) * 0.5f;
    const float mid = (duty_range.high + duty_range.low) * 0.5f;
    const float width = duty_range.high - duty_range.low;
    const float effective = Vdc < Vdc_Mod_Min ? Vdc_Mod_Min : Vdc;
    *span = high - low;
    *limited = *span > effective * width;
    /* 本桥只求一次倒数。饱和时直接把指令跨度映射到可用占空区间。 */
    const float reciprocal = 1.0f / (*limited ? *span : effective);
    const float gain = *limited ? width * reciprocal : reciprocal;
    *scale = *limited ? effective * gain : 1.0f;
    if (!(gain > 0 && isfinite(gain) && *scale > 0 && isfinite(*scale))) return false;
    *corrected = false;
    for (int i = 0; i < 3; ++i) {
        float value = mid + (v[i] - center) * gain;
        if (!isfinite(value)) return false;
        if (value < duty_range.low) {
            value = duty_range.low;
            *corrected = true;
        } else if (value > duty_range.high) {
            value = duty_range.high;
            *corrected = true;
        }
        duty[i] = value;
    }
    return true;
}

bool pe_modulate_prepared(const PePhases *voltage, const PeBridge bridge[2],
                          const float Dc_Bus_Volt_Meas[2], float Vdc_Mod_Min, PeModulation *out)
{
    PeModulation m;
    m.limiting = 0;
    m.corrected = false;
    for (int j = 0; j < 2; ++j) {
        bool limited, corrected;
        if (!PWM_3Ph_Calc(voltage->x + 3*j, Dc_Bus_Volt_Meas[j], Vdc_Mod_Min, bridge[j].duty,
                          m.duty.x + 3*j, &m.span[j], &m.scale[j], &limited, &corrected))
            return false;
        if (limited) m.limiting |= (uint16_t)(1U << j);
        m.corrected |= corrected;
    }
    *out = m;
    return true;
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
