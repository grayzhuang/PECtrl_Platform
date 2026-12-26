/* SPDX-License-Identifier: Apache-2.0 */
#include "Sig_Proc.h"
#include <math.h>

bool pe_in_range(float x, PeRange r)
{
    return isfinite(r.low) && isfinite(r.high) && x >= r.low && x <= r.high;
}

PeScalar pe_limit(float x, PeRange r)
{
    if (!isfinite(x) || !isfinite(r.low) || !isfinite(r.high) || r.low > r.high)
        return (PeScalar){0};
    if (x < r.low) return (PeScalar){r.low, true, true};
    if (x > r.high) return (PeScalar){r.high, true, true};
    return (PeScalar){x, true, false};
}

PeScalar pe_ramp_step(float target, PeRange range, float rise, float fall,
                      float period, float *state)
{
    PeScalar bound = pe_limit(target, range);
    if (!state || !bound.valid || !(period > 0) || rise < 0 || fall < 0) return (PeScalar){0};
    PeScalar step = pe_limit(bound.value - *state, (PeRange){-fall * period, rise * period});
    if (!step.valid) return (PeScalar){0};
    const float raw = *state + step.value;
    if (!isfinite(raw)) return (PeScalar){0};
    *state = raw < range.low ? range.low : raw > range.high ? range.high : raw;
    return (PeScalar){*state, true, step.limited || bound.limited || raw != *state};
}

PeScalar pe_lpf_step(float sample, float alpha, PeFilter *state)
{
    if (!state || !isfinite(sample) || !(alpha > 0 && alpha <= 1)) return (PeScalar){0};
    float value = sample;
    if (state->valid && alpha < 1) {
        value = state->value + alpha * (sample - state->value);
        if (!isfinite(value)) return (PeScalar){0};
    }
    *state = (PeFilter){value, true};
    return (PeScalar){value, true, false};
}

float pe_angle_wrap(float angle)
{
    if (!(fabsf(angle) <= 128.0f * PE_TAU_F)) return NAN;
    float x = fmodf(angle, PE_TAU_F);
    if (x < 0) x += PE_TAU_F;
    return x >= PE_TAU_F ? 0 : x;
}
