/* SPDX-License-Identifier: Apache-2.0 */
#include "Product_Cfg.h"
#include <math.h>

#define SPEED_FILTER_INV_LIMIT (1.0f / 18.0f)

PeDriveConfig ProductConfig_Default(void)
{
    PeDriveConfig c = {.motor = CFG_MOTOR};
    c.period_us = 100;
    c.timeout_us = 5000;
    c.prediction_us = 250;
    c.skew_us = 20;
    c.command_us = 3000;
    c.speed_div = 10;
    c.speed_phase = 9;
    c.max_step = 0.1f;
    c.speed_tau = 0.0002f;
    c.speed_kp = 0.05f;
    c.speed_ki = 1;
    c.speed_rate = 10000;
    c.rpm_max = 3000;
    c.release = 8;
    c.sustained = 12;
    c.instant = 18;
    c.mod.Dc_Bus_Volt_Min = 24;
    c.common_flt.Dc_Bus_Under_Volt = 25;
    c.common_flt.Dc_Bus_Over_Volt = 60;
    c.on_us = c.off_us = 200;
    c.charge_us = 1000;
    c.exit_us = 300;
    c.total_us = 1600;
    c.bridge[0] = c.bridge[1] = (PeBridge){3, 0, {0.1f, 0.9f}};
    c.search.torque = (PeRange){-3, 3};
    c.search.min_d = -3;
    c.search.min_factor = 0.001f;
    c.search.count = c.search.weakening_start = 1;
    c.search.derate = true;
    c.kp = (PeAxes){{1, 1, 2, 2}};
    c.ki = (PeAxes){{1000, 1000, 2000, 2000}};
    c.voltage_max = 20;
    c.decouple = true;
    return c;
}

static bool positive(float x)
{
    return isfinite(x) && x > 0;
}

bool AswParam_Build(const PeDriveConfig *c, uint32_t version, PeDriveParam *out)
{
    PeDriveParam p = {.config = {.motor = MTR_NONE}};
    if (!c || !out || !version) return false;
    const MtrParam_t *record = MtrParam_Find(c->motor);
    if (!MtrParam_Convert(record, &p.machine) || !pe_search_valid(&c->search) ||
        !c->period_us || c->period_us >= c->timeout_us || !c->speed_div ||
        (c->startup_timeout_us && c->startup_timeout_us <= c->period_us) ||
        c->speed_phase >= c->speed_div || c->command_us / c->speed_div < c->period_us ||
        !c->prediction_us || c->skew_us > c->prediction_us || !(fabsf(c->zero) <= 128.0f*PE_TAU_F) ||
        !(c->max_step > 0 && c->max_step < PE_PI_F) || !positive(c->speed_tau) ||
        !positive(c->speed_rate) || !positive(c->rpm_max) || !positive(c->voltage_max) ||
        !isfinite(c->speed_kp) || c->speed_kp < 0 || !isfinite(c->speed_ki) || c->speed_ki < 0 ||
        !isfinite(c->torque_rate) || c->torque_rate < 0 ||
        !(c->release > 0 && c->release < c->sustained && c->sustained < c->instant) ||
        !isfinite(c->instant) || !positive(c->common_flt.Dc_Bus_Under_Volt) ||
        !(c->common_flt.Dc_Bus_Under_Volt < c->common_flt.Dc_Bus_Over_Volt) ||
        !isfinite(c->common_flt.Dc_Bus_Over_Volt) || !positive(c->mod.Dc_Bus_Volt_Min) ||
        (c->bootstrap && (!c->charge_us || !c->exit_us || c->charge_us >= c->total_us)))
        return false;
    for (int j = 0; j < 2; ++j) {
        const PeBridge *b = &c->bridge[j];
        if (!pe_bridge_valid(b) || b->peak >= c->sustained ||
            b->peak > 1e18f) return false;
        p.base.duty[j].width = b->duty.high - b->duty.low;
        p.base.duty[j].mid = (b->duty.high + b->duty.low)*0.5f;
    }
    p.base.peak = c->bridge[0].peak < c->bridge[1].peak ? c->bridge[0].peak : c->bridge[1].peak;
    /* 配置表的每个候选都必须能作为求解分母，包括首点和弱磁扩展。 */
    const float *l = p.machine.inductance.x;
    for (unsigned i = 0; i < c->search.count; ++i) {
        const float factor = 3.0f*p.machine.pairs*
            (p.machine.flux + (l[PE_MD] - l[PE_MQ])*c->search.points[i]);
        if (!(factor > c->search.min_factor) || !isfinite(factor)) return false;
        if (!i) p.base.first_factor = factor;
    }
    p.config = *c;
    p.version = version;
    p.shift = record->shift;
    p.period = (float)c->period_us * 1e-6f;
    /* 与 acquire 的整数微秒对齐，奇数周期只截断半周期。 */
    const uint32_t half = c->period_us/2U;
    const uint32_t sample = 0U - half;
    p.sample_s = (sample <= c->prediction_us ? (float)sample : -(float)half)*1e-6f;
    p.center_s = (float)(c->period_us + half)*1e-6f;
    p.speed_period = p.period*c->speed_div;
    p.speed_ki_ts = c->speed_ki*p.speed_period;
    p.speed_step = c->speed_rate*p.speed_period;
    p.torque_step = c->torque_rate*p.period;
    /* 周期达到 18 倍时间常数时，单精度系数已舍入为 1，避免 FastRTS 指数表越界。 */
    p.alpha = c->speed_tau <= p.period*SPEED_FILTER_INV_LIMIT
              ? 1.0f : 1.0f - expf(-p.period/c->speed_tau);
    if (!positive(p.alpha) || p.alpha > 1 ||
        !isfinite(p.speed_ki_ts) || !positive(p.speed_step) ||
        (c->torque_rate > 0 && !positive(p.torque_step))) return false;
    p.gains.decouple = c->decouple;
    p.gains.kp = c->kp;
    for (int i = 0; i < PE_AXES; ++i) {
        p.gains.ki_ts.x[i] = c->ki.x[i]*p.period;
        p.gains.voltage[i] = (PeRange){-c->voltage_max, c->voltage_max};
        if (!isfinite(c->kp.x[i]) || c->kp.x[i] < 0 ||
            !isfinite(p.gains.ki_ts.x[i]) || c->ki.x[i] < 0) return false;
    }
    p.derived_version = version;
    *out = p;
    return true;
}
