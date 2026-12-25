/* SPDX-License-Identifier: Apache-2.0 */
#include "pe_drive_rte.h"
#include <math.h>

PeStatus pe_drive_init(PeDriveRte *r, const PeDriveConfig *c,
                       uint32_t instance, uint32_t now, uint32_t clock)
{
    if (!r) return PE_INVALID;
    const PeDriveConfig config = c ? *c : (PeDriveConfig){.motor = MTR_NONE};
    *r = (PeDriveRte){.initialized = false};
    r->pwm.inhibited = true;
    r->pwm.top = 10000;
    if (!clock || !AswParam_Build(&config, 1, &r->active) ||
        CtrlSw_Init(&r->drive, instance, &r->active) != PE_OK) {
        r->drive.latched = PE_F_CONFIG;
        return PE_INVALID;
    }
    r->cal.pending = r->active;
    r->start_us = now;
    r->clock = clock;
    r->initialized = true;
    return PE_OK;
}

PeStatus pe_motor_select(PeDriveRte *r, MtrId_t motor, uint32_t now,
                         bool disabled, bool inhibited)
{
    if (!r || !r->initialized || !disabled || !inhibited || r->drive.latched ||
        r->cal.status == PE_READY || r->drive.mode != PE_STANDBY || !r->pwm.inhibited ||
        r->active.version == UINT32_MAX) return PE_REJECTED;
    PeDriveConfig c = r->active.config;
    c.motor = motor;
    PeDriveParam next;
    if (!AswParam_Build(&c, r->active.version + 1U, &next)) return PE_INVALID;
    const uint32_t instance = r->drive.instance;
    const uint32_t cause = r->drive.first_cause, event = r->drive.first_event;
    r->active = next;
    r->cal = (PeCalState){0};
    r->cal.pending = next;
    r->acquired = r->seen_event = r->speed_due = false;
    r->counter = 0;
    r->start_us = now;
    CtrlSw_Init(&r->drive, instance, &r->active);
    r->drive.first_cause = cause;
    r->drive.first_event = event;
    return PE_OK;
}

PeCalStatus pe_calibrate(PeDriveRte *r, PeCalibration q)
{
    if (!r || !r->initialized || !q.authorized || !q.id || q.instance != r->drive.instance)
        return PE_DENIED;
    PeCalState *cal = &r->cal;
    if (q.id == cal->id) return q.base == cal->base ? cal->status : PE_DENIED;
    if (q.id < cal->id || q.base != r->active.version || cal->status == PE_READY)
        return PE_DENIED;
    cal->id = q.id;
    cal->base = q.base;
    cal->status = PE_DENIED;
    PeDriveParam next;
    PeDriveConfig c = r->active.config;
    switch (q.action) {
    case PE_SAVE:
        cal->status = PE_UNSUPPORTED;
        break;
    case PE_DISCARD:
        cal->pending = r->active;
        cal->status = PE_IDLE;
        break;
    case PE_DEFAULTS:
    case PE_EDIT:
        c.kp = q.action == PE_EDIT ? q.kp : ProductConfig_Default().kp;
        if (!AswParam_Build(&c, q.base, &next)) break;
        if (q.action == PE_EDIT) next.machine.resistance = q.resistance;
        if (!pe_machine_valid(&next.machine)) break;
        cal->pending = next;
        cal->status = PE_IDLE;
        break;
    case PE_APPLY:
        if (q.base == UINT32_MAX || r->drive.latched || r->drive.mode != PE_STANDBY ||
            !r->pwm.inhibited || cal->pending.version != q.base) break;
        cal->pending.version = q.base + 1U;
        cal->status = PE_READY;
        break;
    default:
        break;
    }
    return cal->status;
}

static bool frame_valid(const PeDriveInput *in, const PeDriveConfig *c)
{
    if (!in->present || !in->position_valid || in->valid_mask != 63 || in->bus_mask != 3 ||
        !(in->mechanical >= 0 && in->mechanical < PE_TAU_F) ||
        in->now_us - in->time.position_us >= c->period_us) return false;
    for (int j = 0; j < 2; ++j)
        if (in->now_us - in->time.sample_us[j] >= c->period_us || !isfinite(in->dc[j]))
            return false;
    for (int i = 0; i < 6; ++i)
        if (in->identity[i] != i || !isfinite(in->phase.x[i])) return false;
    return true;
}

void pe_rte_inhibit(PeDriveRte *r, PeDriveOutput *out, uint32_t cause, uint32_t event)
{
    if (!r || !out) return;
    if (!r->drive.first_cause) {
        r->drive.first_cause = cause;
        r->drive.first_event = event;
    }
    r->drive.latched |= cause;
    r->drive.mode = PE_FAILURE;
    r->drive.edges.low_reset = false;
    r->pwm.inhibited = true;
    r->pwm.accepted = false;
    out->faults |= r->drive.latched;
    out->mode = PE_FAILURE;
    out->waiting = false;
}

/* 先核对整组，目标驱动与主机虚拟提交互斥。超期不顺延到下一事件。 */
static uint32_t submit(PeDriveRte *r, const PeDriveInput *in, const PeWindowState *window,
                       const PeActuation *a)
{
    PePwm *pwm = &r->pwm;
    if (a->instance != r->drive.instance || a->event != in->event ||
        a->version != r->active.version) return PE_F_DRIVER;
    if (a->gate == PE_GATE_OFF) return 0;
    if (window->late) return PE_F_DEADLINE;
    if (window->available_mask != 63) return PE_F_DRIVER;
    if (a->gate == PE_GATE_PWM) {
        if (a->clock != window->clock || a->load_id != window->load_id) return PE_F_DEADLINE;
        if (!pe_pwm_compare(a, r->active.config.bridge, pwm->top, pwm->compare))
            return PE_F_DRIVER;
        if (window->write) {
            const uint32_t cause = window->write(pwm->compare, &pwm->written);
            if (cause || pwm->written != 63) return cause | PE_F_DRIVER;
            ++r->submissions;
            pwm->accepted = true; /* 仅影子受理，保持输出禁止 */
            return 0;
        }
        pwm->written = 7;
        if (window->late_after_abc) return PE_F_DEADLINE | PE_F_DRIVER;
        pwm->written = 63;
        ++r->submissions;
    } else if (window->write || a->gate != PE_GATE_BOOT || a->valid || a->permit) return PE_F_DRIVER;
    pwm->inhibited = false;
    pwm->accepted = true;
    return 0;
}

static void apply_ready(PeDriveRte *r, PeDriveInput *in, uint32_t faults)
{
    PeCalState *cal = &r->cal;
    if (cal->status != PE_READY) return;
    const PeDriveConfig *c = &r->active.config;
    for (int i = 0; i < 6; ++i)
        if (fabsf(in->phase.x[i]) >= c->release) faults |= PE_F_PHASE;
    for (int j = 0; j < 2; ++j)
        if (in->dc[j] <= c->bridge[j].dc_min || in->dc[j] >= c->dc_high) faults |= PE_F_BUS;
    if (faults || r->drive.latched || r->drive.mode != PE_STANDBY ||
        !in->inhibited || !in->service_released || in->command.enable ||
        !in->command.valid || !in->command.owner || in->now_us - in->command.time_us >= c->command_us ||
        !frame_valid(in, c) || cal->base != r->active.version) {
        cal->pending = r->active;
        cal->status = PE_DENIED;
        return;
    }
    r->active = cal->pending;
    cal->status = PE_APPLIED;
    cal->applied_event = in->event;
    in->version = r->active.version;
}

PeStatus pe_rte_begin(PeDriveRte *r, const PeDriveInput *input, const PeWindowState *w,
                      PeDriveOutput *out, PeDriveInput *prepared)
{
    if (!r || !r->initialized) {
        if (out) *out = (PeDriveOutput){0};
        return PE_INVALID;
    }
    if (!input || !w || !out || !prepared) {
        PeDriveOutput missing = {0};
        if (out) *out = missing;
        pe_rte_inhibit(r, out ? out : &missing, PE_F_DRIVER, input ? input->event : r->event);
        return PE_INVALID;
    }
    *out = (PeDriveOutput){0};
    PeDriveInput in = *input;
    const PeDriveConfig *c = &r->active.config;
    const bool complete = frame_valid(&in, c);
    uint32_t faults = w->faults | (in.trip_mask ? PE_F_TRIP : 0);
    if (in.instance != r->drive.instance || in.version != r->active.version) faults |= PE_F_COMMAND;
    if (!in.service_released) faults |= PE_F_SERVICE;
    if (r->seen_event && in.event == r->event) {
        if (faults) pe_rte_inhibit(r, out, faults, in.event);
        return PE_DUPLICATE;
    }
    r->pwm.inhibited = true;
    r->pwm.accepted = false;
    r->pwm.written = 0;
    if (!r->acquired) {
        /* 首帧前尚无 ASW 调用。故障后只接受另一次禁用、健康且授权的新复位沿。 */
        if (r->drive.latched) {
            PeEdges *edge = &r->drive.edges;
            const PeDriveCommand *cmd = &in.command;
            const bool ok = !faults && !(r->drive.latched & (PE_F_CONFIG | PE_F_SERVICE)) &&
                in.inhibited && complete && cmd->valid && cmd->owner && !cmd->enable &&
                in.now_us - cmd->time_us < c->command_us;
            if (ok && cmd->reset && in.reset_authorized && edge->low_reset &&
                edge->owner == cmd->owner && cmd->sequence != edge->sequence &&
                cmd->sequence - edge->sequence <= UINT32_MAX/2U) {
                r->drive.latched = 0;
                r->drive.mode = PE_SLEEP;
                *edge = (PeEdges){0};
                r->start_us = in.now_us;
                out->mode = PE_SLEEP;
                out->waiting = true;
                return PE_WAIT;
            }
            pe_rte_inhibit(r, out, faults, in.event);
            edge->low_reset = ok && !cmd->reset;
            edge->owner = cmd->owner;
            edge->sequence = cmd->sequence;
            return PE_REJECTED;
        }
        if (pe_fault_timeout(in.now_us, r->start_us, c->timeout_us)) faults |= PE_F_FRAME;
        if (faults) {
            pe_rte_inhibit(r, out, faults, in.event);
            return PE_REJECTED;
        }
        if (!complete || !in.inhibited) {
            out->mode = PE_SLEEP;
            out->waiting = true;
            return PE_WAIT;
        }
        r->acquired = true;
    } else {
        if (in.event != r->event + 1U || in.now_us - r->now_us != c->period_us)
            faults |= PE_F_DEADLINE;
        if (!in.present || in.sample != r->sample + 1U) faults |= PE_F_FRAME;
        for (int j = 0; j < 2; ++j)
            if (in.now_us - in.time.sample_us[j] >= c->period_us) faults |= PE_F_FRAME;
        if (in.now_us - in.time.position_us >= c->period_us) faults |= PE_F_MOTION;
    }
    if (in.time.clock != r->clock || w->clock != r->clock || in.time.load_id != w->load_id ||
        in.time.load_us == in.now_us || in.time.load_us - in.now_us > c->prediction_us)
        faults |= PE_F_DEADLINE;
    r->seen_event = true;
    r->sample = in.sample;
    r->event = in.event;
    r->now_us = in.now_us;
    apply_ready(r, &in, faults);
    if (faults) in.reset_authorized = false;
    r->drive.latched |= faults;
    r->speed_due = r->counter == c->speed_phase;
    r->counter = r->counter + 1U == c->speed_div ? 0 : (uint16_t)(r->counter + 1U);
    ++r->calls;
    *prepared = in;
    return PE_OK;
}

PeStatus pe_rte_finish(PeDriveRte *r, const PeDriveInput *in, const PeWindowState *w,
                       PeDriveOutput *out, PeStatus status)
{
    if (status != PE_OK) {
        pe_rte_inhibit(r, out, PE_F_DRIVER, in->event);
        return status;
    }
    const uint32_t rejected = submit(r, in, w, &out->request);
    if (rejected) pe_rte_inhibit(r, out, rejected, in->event);
    return PE_OK;
}

PeStatus pe_rte_fast_step(PeDriveRte *r, const PeDriveInput *input,
                          const PeWindowState *w, PeDriveOutput *out)
{
    PeDriveInput in;
    const PeStatus ready = pe_rte_begin(r, input, w, out, &in);
    if (ready != PE_OK) return ready;
    const PeStatus status = CtrlSw_Exec(&r->drive, &r->active, &in, r->speed_due, out);
    return pe_rte_finish(r, &in, w, out, status);
}
