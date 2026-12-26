/* SPDX-License-Identifier: Apache-2.0 */
#include "pe_drive_rte_internal.h"
#include "pe_drive_internal.h"
#include "pe_services_internal.h"
#include <math.h>
#include <stddef.h>

PeStatus pe_drive_init(PeDriveRte *r, const PeDriveConfig *c,
                       uint32_t instance, uint32_t now, uint32_t clock)
{
    return pe_drive_init_top(r, c, instance, now, clock, 10000U);
}

PeStatus pe_drive_init_top(PeDriveRte *r, const PeDriveConfig *c, uint32_t instance,
                           uint32_t now, uint32_t clock, uint16_t top)
{
    if (!r) return PE_INVALID;
    const PeDriveConfig config = c ? *c : (PeDriveConfig){.motor = MTR_NONE};
    static const PeDriveRte initial = {.initialized = false};
    *r = initial;
    r->pwm.inhibited = true;
    if (!clock || !AswParam_Build(&config, 1, &r->active) ||
        !pe_pwm_bounds_prepare(r->active.config.bridge, top, &r->pwm.bounds) ||
        CtrlSw_Init(&r->drive, instance, &r->active) != PE_OK) {
        r->drive.latched = PE_F_CONFIG;
        return PE_INVALID;
    }
    r->pwm.top = top;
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
        r->cal.status == PE_READY || r->cal.status == PE_QUEUED ||
        !CtrlSw_ParamValid(&r->drive, &r->active) || r->drive.mode != PE_STANDBY || !r->pwm.inhibited ||
        r->active.version == UINT32_MAX) return PE_REJECTED;
    PeDriveConfig c = r->active.config;
    c.motor = motor;
    PeDriveParam next;
    if (!AswParam_Build(&c, r->active.version + 1U, &next)) return PE_INVALID;
    const uint32_t instance = r->drive.instance;
    const uint32_t cause = r->drive.first_cause, event = r->drive.first_event;
    r->active = next;
    static const PeCalState empty = {0};
    r->cal = empty;
    r->cal.pending = next;
    r->acquired = r->seen_event = r->speed_due = false;
    r->counter = 0;
    r->start_us = now;
    CtrlSw_Init(&r->drive, instance, &r->active);
    r->drive.first_cause = cause;
    r->drive.first_event = event;
    return PE_OK;
}

PeCalStatus pe_cal_request(PeDriveRte *r, PeCalibration q)
{
    if (!r || !r->initialized || !q.authorized || !q.id || q.instance != r->drive.instance)
        return PE_DENIED;
    PeCalState *cal = &r->cal;
    if (q.id == cal->id)
        return q.base == cal->base && q.action == cal->request.action ? cal->status : PE_DENIED;
    if (cal->status == PE_QUEUED || cal->status == PE_READY || q.id < cal->id ||
        q.base != r->active.version || !CtrlSw_ParamValid(&r->drive, &r->active))
        return PE_DENIED;
    if (q.action == PE_APPLY && (r->drive.mode != PE_STANDBY || r->drive.latched ||
                                 !r->pwm.inhibited)) return PE_DENIED;
    cal->id = q.id;
    cal->base = q.base;
    cal->request = q;
    cal->status = PE_QUEUED;
    return PE_QUEUED;
}

static bool speed_rate_only(const PeCalibration *q)
{
    if (q->resistance != 0) return false;
    for (unsigned i = 0; i < PE_AXES; ++i) if (q->kp.x[i] != 0) return false;
    return true;
}

/* 仅后台写未占用区。QUEUED 期间 ISR 继续读旧版，不能换机或覆盖请求。 */
PeCalStatus pe_cal_idle(PeDriveRte *r)
{
    if (!r || !r->initialized) return PE_DENIED;
    PeCalState *cal = &r->cal;
    if (cal->status != PE_QUEUED) return cal->status;
    const PeCalibration *q = &cal->request;
    const PeDriveParam *active = &r->active;
    PeCalStatus result = PE_DENIED;
    PeDriveConfig c = active->config;
    if (q->authorized && q->id == cal->id && q->instance == r->drive.instance &&
        q->base == cal->base && cal->base == active->version &&
        CtrlSw_ParamValid(&r->drive, active)) {
        switch (q->action) {
        case PE_SAVE:
            result = PE_UNSUPPORTED;
            break;
        case PE_DISCARD:
            cal->pending = *active;
            result = PE_IDLE;
            break;
        case PE_DEFAULTS:
        case PE_EDIT:
            /* 非法编辑不能使下一次 APPLY 捡到更早的草稿。 */
            cal->pending.derived_version = 0;
            c.kp = q->action == PE_EDIT ? q->kp : ProductConfig_Default().kp;
            if (!AswParam_Build(&c, q->base, &cal->pending)) break;
            if (q->action == PE_EDIT) cal->pending.machine.resistance = q->resistance;
            if (!pe_machine_valid(&cal->pending.machine)) {
                cal->pending.derived_version = 0;
                break;
            }
            result = PE_IDLE;
            break;
        case PE_APPLY:
        case PE_SPEED_RATE: {
            if (q->base == UINT32_MAX || r->drive.latched) break;
            float resistance = active->machine.resistance;
            if (q->action == PE_APPLY) {
                if (r->drive.mode != PE_STANDBY || !r->pwm.inhibited ||
                    cal->pending.version != q->base || cal->pending.derived_version != q->base)
                    break;
                c.kp = cal->pending.config.kp;
                resistance = cal->pending.machine.resistance;
            } else {
                /* 仅允许收紧速度给定的变化率，不能夹带 PI 或电机参数。 */
                if (!speed_rate_only(q) || r->drive.mode != PE_RUN || r->drive.source != PE_SPEED ||
                    !(q->speed_rate > 0 && q->speed_rate <= c.speed_rate)) break;
                c.speed_rate = q->speed_rate;
            }
            if (!AswParam_Build(&c, q->base + 1U, &cal->pending)) break;
            cal->pending.machine.resistance = resistance;
            if (!pe_machine_valid(&cal->pending.machine)) {
                cal->pending.derived_version = 0;
                break;
            }
            result = PE_READY;
            break;
        }
        default:
            break;
        }
    }
    cal->status = result;
    return result;
}

PeCalStatus pe_calibrate(PeDriveRte *r, PeCalibration q)
{
    const PeCalStatus result = pe_cal_request(r, q);
    return result == PE_QUEUED ? pe_cal_idle(r) : result;
}

static bool frame_valid(const PeDrive *s, const PeDriveInput *in, const PeDriveConfig *c)
{
    const PeAdcQuality *q = &in->adc;
    if (!CtrlSw_AdcMatches(s, in) || (s->adc_version &&
        (q->reason || q->received != 0xffU || q->saturated || q->low || q->high ||
         q->failed || q->bus_failed || q->bus_saturated))) return false;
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

static void latch_fault(PeDriveRte *r, uint32_t cause, uint32_t event)
{
    if (!r->drive.first_cause) {
        r->drive.first_cause = cause;
        r->drive.first_event = event;
    }
    r->drive.latched |= cause;
    r->drive.mode = PE_FAILURE;
    r->drive.edges.low_reset = false;
    r->pwm.inhibited = true;
    r->pwm.accepted = false;
}

void pe_rte_inhibit(PeDriveRte *r, PeDriveOutput *out, uint32_t cause, uint32_t event)
{
    if (!r || !out) return;
    latch_fault(r, cause, event);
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
        if (!a->valid || !a->permit ||
            !pe_pwm_compare_prepared(&a->duty, r->active.config.bridge, pwm))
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

static void apply_ready(PeDriveRte *r, const PeDriveInput *in, uint32_t faults, uint32_t *version)
{
    PeCalState *cal = &r->cal;
    const PeDriveConfig *c = &r->active.config;
    for (int i = 0; i < 6; ++i)
        if (fabsf(in->phase.x[i]) >= c->release) faults |= PE_F_PHASE;
    for (int j = 0; j < 2; ++j)
        if (in->dc[j] <= c->bridge[j].dc_min || in->dc[j] >= c->dc_high) faults |= PE_F_BUS;
    const PeCalibration *q = &cal->request;
    const PeDriveCommand *cmd = &in->command;
    const bool online = q->action == PE_SPEED_RATE;
    const bool allowed = online ?
        (r->drive.mode == PE_RUN && r->drive.source == PE_SPEED && cmd->source == PE_SPEED &&
         cmd->owner == r->drive.owner && cmd->enable && !cmd->reset && isfinite(cmd->target) &&
         pe_in_range(0, cmd->torque) && cal->pending.config.speed_rate == q->speed_rate &&
         q->speed_rate > 0 && q->speed_rate <= c->speed_rate) :
        (q->action == PE_APPLY && r->drive.mode == PE_STANDBY && r->pwm.inhibited &&
         in->inhibited && !cmd->enable);
    if (!allowed || faults || r->drive.latched || !in->service_released || !cmd->valid ||
        !cmd->owner || in->now_us - cmd->time_us >= c->command_us || !frame_valid(&r->drive, in, c) ||
        !q->authorized || !q->id || q->id != cal->id || q->instance != r->drive.instance ||
        q->base != cal->base || cal->base != r->active.version || cal->base == UINT32_MAX ||
        cal->pending.config.motor != c->motor || cal->pending.version != cal->base + 1U ||
        cal->pending.derived_version != cal->pending.version) {
        cal->status = PE_DENIED;
        return;
    }
    /* 只在速度任务本来就要执行时采用新斜率。沿用拍初斜坡和积分，不补调。 */
    if (online && r->counter != c->speed_phase) return;
    r->active = cal->pending;
    r->drive.param.version = r->active.version;
    *version = r->active.version;
    cal->applied_event = in->event;
    cal->status = PE_APPLIED;
}

/* 准入只产生两项可能覆盖原帧的值。保留来帧的错误版本，不能用活动版本掩盖它。 */
typedef struct {
    uint32_t version;
    bool reset_authorized;
} PeFrameStamp;

static const PeDriveOutput empty_output = {0};

static PeStatus admit(PeDriveRte *r, const PeDriveInput *in, const PeWindowState *w,
                      PeDriveOutput *out, PeFrameStamp *stamp)
{
    if (!r || !r->initialized) {
        if (out) *out = empty_output;
        return PE_INVALID;
    }
    if (!in || !w || !out || !stamp) {
        const uint32_t event = in ? in->event : r->event;
        if (out) {
            *out = empty_output;
            pe_rte_inhibit(r, out, PE_F_DRIVER, event);
        } else latch_fault(r, PE_F_DRIVER, event);
        return PE_INVALID;
    }
    const PeDriveConfig *c = &r->active.config;
    uint32_t faults = w->faults | (in->trip_mask ? PE_F_TRIP : 0);
    if (in->instance != r->drive.instance || in->version != r->active.version) faults |= PE_F_COMMAND;
    if (!in->service_released) faults |= PE_F_SERVICE;
    if (!CtrlSw_ParamValid(&r->drive, &r->active)) {
        *out = empty_output;
        if (r->cal.status == PE_READY) r->cal.status = PE_DENIED;
        r->drive.param.valid = false;
        r->drive.speed = (PeSpeed){0};
        r->drive.current = (PeCurrentState){0};
        r->drive.published = false;
        r->pwm.written = 0;
        pe_rte_inhibit(r, out, faults | PE_F_CONFIG, in->event);
        return PE_REJECTED;
    }
    if (r->seen_event && in->event == r->event) {
        *out = empty_output;
        if (faults) {
            if (r->cal.status == PE_READY) r->cal.status = PE_DENIED;
            pe_rte_inhibit(r, out, faults, in->event);
        }
        return PE_DUPLICATE;
    }
    r->pwm.inhibited = true;
    r->pwm.accepted = false;
    r->pwm.written = 0;
    if (!r->acquired) {
        const bool complete = frame_valid(&r->drive, in, c);
        /* 首帧前尚无 ASW 调用。故障后只接受另一次禁用、健康且授权的新复位沿。 */
        if (r->drive.latched) {
            *out = empty_output;
            PeEdges *edge = &r->drive.edges;
            const PeDriveCommand *cmd = &in->command;
            const bool ok = !faults && !(r->drive.latched & (PE_F_CONFIG | PE_F_SERVICE)) &&
                in->inhibited && complete && cmd->valid && cmd->owner && !cmd->enable &&
                in->now_us - cmd->time_us < c->command_us;
            if (ok && cmd->reset && in->reset_authorized && edge->low_reset &&
                edge->owner == cmd->owner && cmd->sequence != edge->sequence &&
                cmd->sequence - edge->sequence <= UINT32_MAX/2U) {
                r->drive.latched = 0;
                r->drive.mode = PE_SLEEP;
                *edge = (PeEdges){0};
                r->start_us = in->now_us;
                out->mode = PE_SLEEP;
                out->waiting = true;
                return PE_WAIT;
            }
            pe_rte_inhibit(r, out, faults, in->event);
            edge->low_reset = ok && !cmd->reset;
            edge->owner = cmd->owner;
            edge->sequence = cmd->sequence;
            return PE_REJECTED;
        }
        if (pe_fault_timeout(in->now_us, r->start_us, c->timeout_us)) faults |= PE_F_FRAME;
        if (faults) {
            *out = empty_output;
            pe_rte_inhibit(r, out, faults, in->event);
            return PE_REJECTED;
        }
        if (!complete || !in->inhibited) {
            *out = empty_output;
            out->mode = PE_SLEEP;
            out->waiting = true;
            return PE_WAIT;
        }
        r->acquired = true;
    } else {
        if (in->event != r->event + 1U || in->now_us - r->now_us != c->period_us)
            faults |= PE_F_DEADLINE;
        if (!in->present || in->sample != r->sample + 1U) faults |= PE_F_FRAME;
        for (int j = 0; j < 2; ++j)
            if (in->now_us - in->time.sample_us[j] >= c->period_us) faults |= PE_F_FRAME;
        if (in->now_us - in->time.position_us >= c->period_us) faults |= PE_F_MOTION;
    }
    if (in->time.clock != r->clock || w->clock != r->clock || in->time.load_id != w->load_id ||
        in->time.load_us == in->now_us || in->time.load_us - in->now_us > c->prediction_us)
        faults |= PE_F_DEADLINE;
    r->seen_event = true;
    r->sample = in->sample;
    r->event = in->event;
    r->now_us = in->now_us;
    stamp->version = in->version;
    if (r->cal.status == PE_READY) apply_ready(r, in, faults, &stamp->version);
    stamp->reset_authorized = !faults && in->reset_authorized;
    r->drive.latched |= faults;
    r->speed_due = r->counter == c->speed_phase;
    r->counter = r->counter + 1U == c->speed_div ? 0 : (uint16_t)(r->counter + 1U);
    ++r->calls;
    return PE_OK;
}

static void prepare_frame(PeDriveInput *prepared, const PeDriveInput *in, const PeFrameStamp *stamp)
{
    *prepared = *in;
    prepared->version = stamp->version;
    prepared->reset_authorized = stamp->reset_authorized;
}

PeStatus pe_rte_begin(PeDriveRte *r, const PeDriveInput *input, const PeWindowState *w,
                      PeDriveOutput *out, PeDriveInput *prepared)
{
    PeFrameStamp stamp;
    const PeStatus ready = admit(r, input, w, out, prepared ? &stamp : NULL);
    if (ready == PE_OK) {
        *out = empty_output;
        prepare_frame(prepared, input, &stamp);
    }
    return ready;
}

PeStatus pe_rte_finish(PeDriveRte *r, const PeDriveInput *in, const PeWindowState *w,
                       PeDriveOutput *out, PeStatus status)
{
    if (!CtrlSw_ParamValid(&r->drive, &r->active)) {
        r->drive.param.valid = false;
        out->request = empty_output.request;
        pe_rte_inhibit(r, out, PE_F_CONFIG, in->event);
        return PE_REJECTED;
    }
    if (status != PE_OK) {
        pe_rte_inhibit(r, out, PE_F_DRIVER, in->event);
        return status;
    }
    const uint32_t rejected = submit(r, in, w, &out->request);
    if (rejected) pe_rte_inhibit(r, out, rejected, in->event);
    return PE_OK;
}

static PeStatus execute(PeDriveRte *r, const PeDriveInput *in, const PeWindowState *w,
                        PeDriveOutput *out)
{
    const PeStatus status = CtrlSw_ExecActive(&r->drive, &r->active, in, r->speed_due, out);
    return pe_rte_finish(r, in, w, out, status);
}

/* 仅切版或撤销复位授权时生成私有帧，调用方持有的采样快照始终只读。 */
static PeStatus execute_adjusted(PeDriveRte *r, const PeDriveInput *input, const PeWindowState *w,
                                 PeDriveOutput *out, const PeFrameStamp *stamp)
{
    PeDriveInput in;
    prepare_frame(&in, input, stamp);
    return execute(r, &in, w, out);
}

PeStatus pe_rte_fast_step(PeDriveRte *r, const PeDriveInput *input,
                          const PeWindowState *w, PeDriveOutput *out)
{
    PeFrameStamp stamp;
    const PeStatus ready = admit(r, input, w, out, &stamp);
    if (ready != PE_OK) return ready;
    /* 同步入口成功时，整组输出只由 ASW 初始化。 */
    if (stamp.version != input->version || stamp.reset_authorized != input->reset_authorized)
        return execute_adjusted(r, input, w, out, &stamp);
    return execute(r, input, w, out);
}
