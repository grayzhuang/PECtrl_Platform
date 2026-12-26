/* SPDX-License-Identifier: Apache-2.0 */
#include "BSW_Service_Internal.h"
#include <math.h>
#include <float.h>

bool pe_command_pair(uint16_t enable, uint16_t reset, bool mapped, PeDriveCommand *cmd)
{
    if (!cmd) return false;
    const bool valid = cmd->valid && mapped && (enable == 0 || enable == 3) &&
        (reset == 0 || reset == 3) && !(enable && reset) &&
        (cmd->source == PE_TORQUE || cmd->source == PE_SPEED) &&
        isfinite(cmd->target) && pe_in_range(0, cmd->torque) &&
        (!enable || cmd->torque.low != cmd->torque.high);
    cmd->valid = valid;
    cmd->enable = valid && enable == 3;
    cmd->reset = valid && reset == 3;
    return valid;
}

bool pe_adc_convert(uint16_t code, PeAdc cal, float *value)
{
    if (!value || !cal.max_code || code > cal.max_code ||
        !pe_in_range(cal.zero, (PeRange){0, (float)cal.max_code}) ||
        !isfinite(cal.scale) || cal.scale == 0) return false;
    const float result = ((float)code - cal.zero)*cal.scale;
    if (!isfinite(result)) return false;
    *value = result;
    return true;
}

/* 板级兼容算法固定为 12 位、3 V、2.048 V 参考。运算顺序与原始帧路径相同。 */
#define ADC_LSB (3.0f / 4095.0f)
#define ADC_INV_REFERENCE_V (1.0f / 2.048f)

bool pe_adc_prepare(const PeAdcConfig *c, uint32_t version, PeAdcSetup *out)
{
    if (!c || !out || !version ||
        (c->zero_source != PE_ADC_AUTO && c->zero_source != PE_ADC_MANUAL) ||
        (c->gain_source != PE_ADC_AUTO && c->gain_source != PE_ADC_MANUAL) ||
        !(c->zero_code >= 0 && c->zero_code < 4095.0f) ||
        !(c->gain > 0 && isfinite(c->gain))) return false;
    const float scale = ADC_LSB*c->gain;
    /* 下游最大倍率小于 100，保证整段码域的工程量可表示。 */
    if (!(scale > 0 && scale <= FLT_MAX/(4095.0f*100.0f))) return false;
    *out = (PeAdcSetup){*c, scale, version};
    return true;
}

/* 码域和统一倍率在上游已校验，正常路径只判电压窗。 */
static inline bool current_window(const PeAdcBoard *b, float v, uint16_t bit, PeAdcQuality *q)
{
    if (v <= b->action.low) q->low |= bit;
    else if (v > b->action.high) q->high |= bit;
    else if (!(q->saturated & bit)) {
        if (v >= b->recovery.low && v <= b->recovery.high) q->recovery |= bit;
        return true;
    }
    return false;
}

bool pe_adc_current_window(const PeAdcBoard *b, float v, uint16_t bit, PeAdcQuality *q)
{
    if (!b || !q || !bit) return false;
    if (isfinite(v)) return current_window(b, v, bit, q);
    q->failed |= bit;
    return false;
}

uint16_t pe_adc_decode(const PeAdcBoard *b, const PeAdcSetup *setup, PeAdcData *f, PeAdcQuality *q)
{
    const PeAdcConfig *c = &setup->config;
    const uint16_t gnd = f->raw[10], ref = f->raw[11];
    f->manual = (uint16_t)((c->zero_source == PE_ADC_MANUAL ? 1U : 0U) |
                           (c->gain_source == PE_ADC_MANUAL ? 2U : 0U));
    q->received = 0xffU;
    /* 即使两项均为手动，参考异常也禁止本组换算。禁止沿用前一拍系数。 */
    if (ref <= gnd || ref >= 4095U) {
        q->reason = PE_ADC_REFERENCE;
    } else {
        f->zero_code = c->zero_source == PE_ADC_MANUAL ? c->zero_code : (float)gnd;
        if (c->gain_source == PE_ADC_MANUAL) {
            f->gain = c->gain;
            f->scale = setup->manual_scale;
        } else {
            f->gain = ((float)ref - (float)gnd)*ADC_LSB*ADC_INV_REFERENCE_V;
            f->scale = ADC_LSB*f->gain;
        }
        if (!(f->scale > 0 && f->scale <= FLT_MAX/(4095.0f*100.0f) &&
              f->zero_code >= 0 && f->zero_code < 4095.0f)) q->reason = PE_ADC_FACTOR;
    }
    if (q->reason) {
        f->scale = f->gain = f->zero_code = 0;
        q->failed = 0xffU;
        q->bus_failed = 3U;
        for (unsigned i = 0; i < 10; ++i) {
            f->volts[i] = 0;
            if (f->raw[b->pin[i]] != 4095U) continue;
            if (i < 8) q->saturated |= (uint16_t)(1U << i);
            else q->bus_saturated |= (uint16_t)(1U << (i-8U));
        }
        return 0;
    }

    const float zero = f->zero_code, scale = f->scale;
    for (unsigned i = 0; i < 8; ++i) {
        const uint16_t bit = (uint16_t)(1U << i), code = f->raw[b->pin[i]];
        if (code > 4095U) {
            f->volts[i] = 0;
            q->failed |= bit;
            continue;
        }
        if (code == 4095U) q->saturated |= bit;
        const float v = ((float)code - zero)*scale;
        f->volts[i] = v;
        current_window(b, v, bit, q);
    }
    for (unsigned j = 0; j < 2; ++j) {
        const uint16_t bit = (uint16_t)(1U << j), code = f->raw[b->pin[8U+j]];
        f->volts[8U+j] = code <= 4095U ? ((float)code - zero)*scale : 0;
        if (code == 4095U) q->bus_saturated |= bit;
        if (code >= 4095U || (float)code < zero) q->bus_failed |= bit;
    }
    return (uint16_t)(q->received & ~(q->failed | q->saturated | q->low | q->high));
}

bool pe_pwm_bounds_prepare(const PeBridge bridge[2], uint16_t top, PePwmBounds *out)
{
    if (!top) return false;
    PePwmBounds bounds;
    for (unsigned j = 0; j < 2; ++j) {
        const PeRange d = bridge[j].duty;
        /* 按本机单精度商找首末计数。乘积取整会误判端点。用宽中点避免 C28x 回绕。 */
        uint32_t lo = 0, hi = top;
        while (lo < hi) {
            const uint32_t mid = (lo + hi) >> 1;
            if ((float)mid / top < d.low) lo = mid + 1U;
            else hi = mid;
        }
        bounds.low[j] = (uint16_t)lo;
        lo = 0;
        hi = top;
        while (lo < hi) {
            const uint32_t mid = (lo + hi + 1U) >> 1;
            if ((float)mid / top > d.high) hi = mid - 1U;
            else lo = mid;
        }
        if (lo < bounds.low[j]) return false;
        bounds.high[j] = (uint16_t)lo;
    }
    *out = bounds;
    return true;
}

static bool pwm_quantize(const PePhases *duty, const PeBridge bridge[2], uint16_t top,
                         const PePwmBounds *bounds, uint16_t compare[6])
{
    uint16_t next[6];
    for (unsigned j = 0; j < 2; ++j) {
        const PeRange range = bridge[j].duty;
        const uint16_t low = bounds->low[j], high = bounds->high[j];
        for (unsigned k = 0; k < 3; ++k) {
            const unsigned i = 3U*j + k;
            const float d = duty->x[i];
            if (!isfinite(d)) return false;
            /* 越界值直接取端计数，避免大数参与乘法和无符号转换。 */
            if (d <= range.low) next[i] = low;
            else if (d >= range.high) next[i] = high;
            else {
                const uint16_t n = (uint16_t)floorf(d*top + 0.5f);
                next[i] = n < low ? low : n > high ? high : n;
            }
        }
    }
    for (int i = 0; i < 6; ++i) compare[i] = next[i];
    return true;
}

bool pe_pwm_compare(const PeActuation *r, const PeBridge bridge[2],
                    uint16_t top, uint16_t compare[6])
{
    PePwmBounds bounds;
    if (!r || !compare || !bridge || !r->valid || !r->permit ||
        r->gate != PE_GATE_PWM || !pe_bridge_valid(&bridge[0]) ||
        !pe_bridge_valid(&bridge[1])) return false;
    /* 独立入口没有跨调用冻结的配置。 */
    return pe_pwm_bounds_prepare(bridge, top, &bounds) &&
           pwm_quantize(&r->duty, bridge, top, &bounds, compare);
}

bool pe_pwm_compare_prepared(const PePhases *duty, const PeBridge bridge[2], PePwm *pwm)
{
    return pwm_quantize(duty, bridge, pwm->top, &pwm->bounds, pwm->compare);
}
