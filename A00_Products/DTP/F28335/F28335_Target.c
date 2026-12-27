/* SPDX-License-Identifier: Apache-2.0 */
#include "F28335_Target.h"
#include "Drive_RTE_Internal.h"
#include "Drive_Ctrl_Internal.h"
#include <math.h>
#include <stddef.h>

/* 离线配置。窗口和容差需用已确认无流的板卡重新核验。 */
#define ZERO_NOMINAL_V 1.65f
#define ZERO_BAND_V 0.050f
#define ZERO_SPAN_V 0.010f
#define ZERO_STILL_CODES 2
#define ZERO_INV_SAMPLES (1.0f / PE_ZERO_SAMPLES)

static void reset_zero(PeTarget *t);

PeStatus pe_target_init(PeTarget *t, const PeDriveConfig *config)
{
    if (!t) return PE_INVALID;
    t->busy = false;
    t->entries = t->completed = t->reentries = 0;
    t->tbprd = 0;
    t->output = (PeDriveOutput){0};
    t->status = PE_INVALID;
    t->input = (PeDriveInput){0};
    t->nominal_us = t->samples = 0;
    t->adc_misses = t->spi_errors = 0;
    static const PeTargetAdc empty_adc = {.recorded = false};
    t->adc = empty_adc;
    const PeAdcConfig automatic = {PE_ADC_AUTO, PE_ADC_AUTO, 0, 1};
    pe_adc_prepare(&automatic, 1, &t->adc.active);
    t->clock_started = false;
    reset_zero(t);
    t->rdc = (PeRdcDiag){0};
    t->trip_phases = 0;
    /* 先检查计数器范围，再乘。上下计数每周期走两段 TBPRD。 */
    if (!config || config->period_us > 2UL * UINT16_MAX / PE_SYSCLK_MHZ ||
        (config->period_us * PE_SYSCLK_MHZ) % 2UL) {
        pe_drive_init_top(&t->rte, NULL, 1, 0, 1, 0, true);
        return PE_INVALID;
    }
    PeDriveConfig board = *config;
    if (!board.startup_timeout_us) board.startup_timeout_us = PE_STARTUP_LIMIT_US;
    const uint16_t top = (uint16_t)(board.period_us * PE_SYSCLK_MHZ / 2UL);
    if (pe_drive_init_top(&t->rte, &board, 1, 0, 1, top, true) != PE_OK) return PE_INVALID;
    t->tbprd = top;
    t->status = PE_WAIT;
    return PE_OK;
}

static uint16_t bridge_mask(uint16_t phases)
{
    return (uint16_t)(((phases & 7U) ? 1U : 0U) | ((phases & 56U) ? 2U : 0U));
}

/* 顺序只在这里定义。动作有效区沿用原板级判据，恢复窗为离线示例。 */
const PeAdcBoard pe_f28335_adc_board = {
    {1, 0, 4, 2, 3, 5, 7, 8, 6, 9}, {0.6f, 2.8f}, {0.65f, 2.75f}
};

static void reset_zero(PeTarget *t)
{
    static const PeZero initial = {0};
    t->zero = initial;
    for (int i = 0; i < 8; ++i) t->zero.offset[i] = ZERO_NOMINAL_V;
    t->dc_current_valid = 0;
    t->dc_current[0] = t->dc_current[1] = 0;
}

PeStatus pe_target_adc_configure(PeTarget *t, const PeAdcConfig *config, uint32_t base,
                                 uint32_t now, bool stopped, bool inhibited)
{
    if (!t || !config || !t->rte.initialized) return PE_INVALID;
    PeDriveRte *r = &t->rte;
    const bool startup = !t->entries && r->drive.mode == PE_SLEEP;
    if (!stopped || !inhibited || t->busy || !r->pwm.inhibited ||
        (!startup && (r->drive.mode != PE_STANDBY || !t->input.inhibited || t->input.command.enable)) ||
        t->trip_phases || r->drive.latched ||
        r->cal.status == PE_QUEUED || r->cal.status == PE_READY ||
        base != t->adc.active.version || base == UINT32_MAX) return PE_REJECTED;
    PeAdcSetup next;
    if (!pe_adc_prepare(config, base+1U, &next)) return PE_INVALID;
    /* 停触发后独占重建，保留控制参数、事件计数和首因。 */
    const uint32_t cause = r->drive.first_cause, event = r->drive.first_event;
    Mtr_Ctrl_Init(&r->drive, r->drive.instance, &r->active);
    r->drive.first_cause = cause;
    r->drive.first_event = event;
    r->drive.adc_version = next.version;
    r->counter = 0;
    r->acquired = r->speed_due = false;
    r->start_us = now;
    t->adc.active = next;
    t->adc.frame = (PeAdcData){0};
    t->input = (PeDriveInput){0};
    t->output = (PeDriveOutput){0};
    t->rdc.history = false;
    t->clock_started = false;
    reset_zero(t);
    t->status = PE_WAIT;
    return PE_OK;
}

static void convert_adc(PeTarget *t, const PeF28335Raw *raw)
{
    PeDriveInput *in = &t->input;
    PeAdcQuality *q = &in->adc;
    PeAdcData *f = &t->adc.frame;
    q->instance = in->instance;
    q->event = in->event;
    q->version = t->adc.active.version;
    q->offsets_ready = t->zero.ready;
    if (!t->rte.acquired) t->rte.drive.adc_version = q->version;
    q->saturated = q->low = q->high = q->failed = q->recovery = 0;
    q->bus_saturated = q->bus_failed = q->reason = 0;
    in->present = raw->adc_ready;
    if (!raw->adc_ready) {
        t->dc_current_valid = 0;
        in->valid_mask = in->bus_mask = q->received = 0;
        in->sample = q->sample = q->time_us = 0;
        for (unsigned i = 0; i < 6; ++i) {
            in->identity[i] = 0;
            in->phase.x[i] = 0;
        }
        in->Dc_Bus_Volt_Meas[0] = in->Dc_Bus_Volt_Meas[1] = 0;
        static const PeAdcData empty = {0};
        *f = empty;
        q->reason = PE_ADC_MISSING;
        ++t->adc_misses;
    } else {
        q->sample = in->sample = ++t->samples;
        q->time_us = in->time.sample_us[0];
        for (unsigned i = 0; i < 12; ++i) f->raw[i] = raw->adc[i];
        const uint16_t mask = pe_adc_decode(&pe_f28335_adc_board, &t->adc.active, f, q);
        in->valid_mask = mask & 63U;
        t->dc_current_valid = mask >> 6;
        in->bus_mask = (uint16_t)(3U & ~q->bus_failed);
        for (unsigned i = 0; i < 6; ++i) {
            in->identity[i] = (uint16_t)i;
            in->phase.x[i] = (mask & (1U << i)) ?
                (f->volts[i] - t->zero.offset[i])*24.99f : 0;
        }
        for (unsigned j = 0; j < 2; ++j) {
            in->Dc_Bus_Volt_Meas[j] = (in->bus_mask & (1U << j)) ? f->volts[8U+j]*99.920457f : 0;
            if (t->dc_current_valid & (1U << j))
                t->dc_current[j] = (f->volts[6U+j] - t->zero.offset[6U+j])*24.99f;
        }
    }
    /* 首次异常同时冻结全部通道。没有 ADC 帧时只留事件，不沿用旧原码或系数。 */
    if (!t->adc.recorded && (in->bus_mask != 3U || in->valid_mask != 63U ||
                             t->dc_current_valid != 3U)) {
        t->adc.first = *q;
        t->adc.first_data = *f;
        t->adc.recorded = true;
    }
}

/* 两个 12 位机械码的最短有向差，半圈歧义由步进限值否决。 */
static int16_t delta_codes(uint16_t a, uint16_t b)
{
    return (int16_t)((a + 6144U - b) & 4095U) - 2048;
}

static uint32_t resolver(PeTarget *t, const PeF28335Raw *raw)
{
    PeRdcDiag *d = &t->rdc;
    const uint16_t code = raw->position_word >> 4;
    d->fault = 0;
    d->delta = 0;
    if (raw->position_status != PE_RDC_OK) {
        ++t->spi_errors;
        d->fault |= raw->position_status == PE_RDC_STALE ? PE_RDC_OLD :
                    raw->position_status == PE_RDC_TIMEOUT ? PE_RDC_LATE : PE_RDC_OVERFLOW;
    } else if (raw->rdc_fault) {
        d->fault |= raw->rdc_fault;
        for (int i = 0; i < 8; ++i)
            if (raw->rdc_fault & (1U << i)) ++d->device_count[i];
    } else if (d->history) {
        d->delta = delta_codes(code, d->last_good);
        if (fabsf((float)d->delta * (PE_TAU_F / 4096.0f)) > t->rte.active.config.max_step)
            d->fault |= PE_RDC_JUMP;
    }
    if (d->fault) {
        d->latched |= d->fault;
        ++d->failed;
        ++d->consecutive;
        d->bad_word = raw->position_word;
        d->bad_reason = d->fault;
        d->bad_delta = d->delta;
        d->bad_event = t->input.event;
        d->bad_us = raw->irq_us;
        d->history = false;
        t->input.position_valid = false;
        t->input.mechanical = 0;
        return PE_F_MOTION;
    }
    d->last_good = code;
    d->history = true;
    d->consecutive = 0;
    const uint16_t angle = (uint16_t)((code + 4096U - 4025U) & 4095U);
    t->input.mechanical = (float)angle * (PE_TAU_F / 4096.0f);
    t->input.position_valid = true;
    return 0;
}

static uint32_t calibrate(PeTarget *t, uint32_t faults)
{
    PeZero *z = &t->zero;
    PeDriveInput *in = &t->input;
    const PeDrive *s = &t->rte.drive;
    const uint32_t age = in->now_us - s->entered_us;
    const bool complete = in->valid_mask == 63 && in->bus_mask == 3 &&
                          t->dc_current_valid == 3;
    const bool safe = in->inhibited && !in->trip_mask && !s->latched && !faults;
    in->self_test_ok = complete && safe && (s->mode == PE_INIT ? age >= PE_ZERO_SETTLE_US :
                                             s->mode != PE_SLEEP);
    in->offsets_ok = z->ready && in->self_test_ok;
    if (z->ready || s->mode != PE_CALIB) return 0;
    if (age >= t->rte.active.config.startup_timeout_us) z->reason |= PE_ZERO_EXPIRED;
    if (!safe || z->pending) z->reason |= PE_ZERO_INTERRUPTED;
    if (!complete || faults) {
        z->bad_channels = (uint16_t)(0xffU & ~(in->valid_mask | (t->dc_current_valid << 6)));
        z->reason |= PE_ZERO_INPUT;
    }
    if (z->reason) return PE_F_CONFIG;

    if (!z->count) z->anchor = t->rdc.last_good;
    const int16_t move = delta_codes(t->rdc.last_good, z->anchor);
    if (move < -ZERO_STILL_CODES || move > ZERO_STILL_CODES) z->reason |= PE_ZERO_MOVING;
    for (int i = 0; i < 8; ++i) {
        const float v = t->adc.frame.volts[i];
        if (!z->count || v < z->low[i]) z->low[i] = v;
        if (!z->count || v > z->high[i]) z->high[i] = v;
        uint16_t reason = 0;
        if (fabsf(v - ZERO_NOMINAL_V) > ZERO_BAND_V) reason |= PE_ZERO_RANGE;
        if (z->high[i] - z->low[i] > ZERO_SPAN_V) reason |= PE_ZERO_SPREAD;
        if (reason) {
            z->bad_channels |= (uint16_t)(1U << i);
            z->reason |= reason;
        }
    }
    if (z->reason) return PE_F_CONFIG;
    /* 累计相对名义中点的差，减少单精度累加误差。最后一拍仍用原工作组。 */
    for (int i = 0; i < 8; ++i) z->sum_delta[i] += t->adc.frame.volts[i] - ZERO_NOMINAL_V;
    if (++z->count == PE_ZERO_SAMPLES) {
        for (int i = 0; i < 8; ++i)
            z->candidate[i] = ZERO_NOMINAL_V + z->sum_delta[i]*ZERO_INV_SAMPLES;
        z->pending = true;
    }
    return 0;
}

static uint32_t acquire(PeTarget *t, const PeF28335Raw *raw, uint32_t event,
                        const PeDriveCommand *simulation)
{
    const PeDriveConfig *c = &t->rte.active.config;
    const uint32_t period = c->period_us;
    /* 首拍定基，后续按载波名义周期推进。 */
    if (t->clock_started) {
        t->nominal_us += period;
    } else {
        t->clock_started = true;
        t->nominal_us = raw->irq_us;
    }
    const uint32_t now = t->nominal_us;
    PeDriveInput *in = &t->input;
    in->now_us = now;
    in->time.clock = t->rte.clock;
    in->time.position_us = now;
    in->time.sample_us[0] = in->time.sample_us[1] = now - period/2U;
    in->time.load_us = now + period;
    in->time.load_id = event + 1U;
    in->time.center_us[0] = in->time.center_us[1] = in->time.load_us + period/2U;
    in->inhibited = raw->inhibited;
    in->service_released = true;
    in->reset_authorized = false;
    in->bootstrap_id = 0;
    in->charging_mask = in->exited_mask = 0;
    t->trip_phases |= raw->trip_phases;
    in->trip_mask = bridge_mask(t->trip_phases);
    convert_adc(t, raw);
    const uint32_t faults = resolver(t, raw);
    const uint32_t zero_faults = calibrate(t, faults);
    /* 离线产品仅有本地禁用命令，没有使能或清锁源。 */
    PeDriveCommand *cmd = &in->command;
    cmd->owner = 1;
    cmd->valid = true;
    cmd->sequence = event;
    cmd->time_us = now;
    cmd->torque = c->search.torque;
    cmd->reset = cmd->direct_authorized = false;
    cmd->direct.d = cmd->direct.q = 0;
#if defined(PE_VIRTUAL_IO)
    cmd->source = simulation ? simulation->source : PE_TORQUE;
    cmd->target = simulation ? simulation->target : 0;
    cmd->enable = simulation && simulation->enable;
#else
    (void)simulation;
    cmd->source = PE_TORQUE;
    cmd->target = 0;
    cmd->enable = false;
#endif
    return faults | zero_faults;
}

static PeStatus dispatch(PeTarget *t, uint32_t now, const PeDriveInput *frame,
                         const PeF28335Raw *raw, const PeDriveCommand *simulation)
{
    if (!t || !t->rte.initialized) return PE_INVALID;
    const uint32_t event = t->entries++;
    if (t->busy) {
        ++t->reentries;
        return PE_REJECTED;
    }
    t->busy = true;
    /* 取得本实例独占的本拍快照。重入时不得覆盖外层正在使用的帧。 */
    PeWindowState window = {.load_id = event + 1U, .clock = t->rte.clock, .available_mask = 63};
    if (raw) {
        t->input.instance = t->rte.drive.instance;
        t->input.version = t->rte.active.version;
        t->input.event = event;
        window.faults = acquire(t, raw, event, simulation);
    } else {
        if (frame) t->input = *frame;
        else {
            static const PeDriveInput missing = {.service_released = true};
            t->input = missing;
            t->input.instance = t->rte.drive.instance;
            t->input.version = t->rte.active.version;
        }
        t->input.event = event;
        t->input.now_us = now;
    }
    t->status = Rte_Execute(&t->rte, &t->input, &window, &t->output,
                            raw ? PE_PATH_ACTIVE : PE_PATH_FRAME);
    if (t->status == PE_OK) ++t->completed;
    t->busy = false;
    return t->status;
}

PeStatus pe_target_pwm_step(PeTarget *t, uint32_t now_us, const PeDriveInput *frame)
{
    return dispatch(t, now_us, frame, NULL, NULL);
}

PeStatus pe_target_io_step(PeTarget *t, const PeF28335Raw *raw)
{
    return raw ? dispatch(t, 0, NULL, raw, NULL) : PE_INVALID;
}

#if defined(PE_VIRTUAL_IO)
PeStatus pe_target_virtual_step(PeTarget *t, const PeF28335Raw *raw, const PeDriveCommand *cmd)
{
    return raw && cmd ? dispatch(t, 0, NULL, raw, cmd) : PE_INVALID;
}
#endif

void pe_target_finish(PeTarget *t, uint16_t trips)
{
    t->trip_phases |= trips;
    if (t->trip_phases) t->rte.drive.trip_bridge |= bridge_mask(t->trip_phases);
    if (trips) pe_rte_inhibit(&t->rte, &t->output, PE_F_TRIP, t->input.event);
    PeZero *z = &t->zero;
    if (!z->ready && t->output.faults && z->count)
        z->reason |= PE_ZERO_INTERRUPTED;
    if (z->pending) {
        z->pending = false;
        if (z->reason || t->status != PE_OK || t->rte.drive.mode != PE_CALIB ||
            !t->rte.pwm.inhibited || t->trip_phases) {
            z->reason |= PE_ZERO_INTERRUPTED;
            return;
        }
        for (int i = 0; i < 8; ++i) z->offset[i] = z->candidate[i];
        z->ready = true;
    }
}
