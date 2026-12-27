/* SPDX-License-Identifier: Apache-2.0 */
#include "Drive_RTE_Internal.h"
#include "Drive_Ctrl_Internal.h"
#include "BSW_Service_Internal.h"
#include <math.h>
#include <stddef.h>

PeStatus pe_drive_init(PeDriveRte *r, const PeDriveConfig *c,
                       uint32_t instance, uint32_t now, uint32_t clock)
{
    if (!r) return PE_INVALID;
    return pe_drive_init_top(r, c, instance, now, clock, 10000U, false);
}

PeStatus pe_drive_init_top(PeDriveRte *r, const PeDriveConfig *c, uint32_t instance,
                           uint32_t now, uint32_t clock, uint16_t top, bool interior)
{
    const PeDriveConfig config = c ? *c : (PeDriveConfig){.motor = MTR_NONE};
    static const PeDriveRte initial = {.initialized = false};
    *r = initial;
    r->pwm.inhibited = true;
    if (!instance || !clock || !AswParam_Build(&config, 1, &r->active) ||
        !pe_pwm_bounds_prepare(r->active.config.bridge, top, &r->pwm.bounds)) goto invalid;
    if (interior) {
        /* 初始化时与驱动允许的计数取交集，快环直接使用本实例的上下界。 */
        PePwmBounds *bounds = &r->pwm.bounds;
        for (int j = 0; j < 2; ++j) {
            if (bounds->low[j] == 0) bounds->low[j] = 1;
            if (bounds->high[j] == top) bounds->high[j] = top - 1U;
            if (bounds->low[j] > bounds->high[j]) goto invalid;
        }
    }
    Mtr_Ctrl_Init(&r->drive, instance, &r->active);
    r->pwm.top = top;
    r->cal.pending = r->active;
    r->start_us = now;
    r->clock = clock;
    r->initialized = true;
    return PE_OK;
invalid:
    r->drive.latched = PE_F_CONFIG;
    return PE_INVALID;
}

PeStatus pe_motor_select(PeDriveRte *r, MtrId_t motor, uint32_t now,
                         bool disabled, bool inhibited)
{
    if (!r || !r->initialized || !disabled || !inhibited || r->drive.latched ||
        r->cal.status == PE_READY || r->cal.status == PE_QUEUED ||
        r->drive.mode != PE_STANDBY || !r->pwm.inhibited ||
        r->active.version == UINT32_MAX) return PE_REJECTED;
    const MtrParam_t *record = MtrParam_Find(motor);
    PeMachine machine;
    if (!MtrParam_Convert(record, &machine)) return PE_INVALID;
    /* 只重算与新机组合的固定点分母。失败前不改活动组。 */
    const PeSearch *search = &r->active.config.search;
    const float *l = machine.inductance.x;
    float first_factor = 0;
    for (unsigned i = 0; i < search->count; ++i) {
        const float factor = 3.0f*machine.pairs*
            (machine.flux + (l[PE_MD] - l[PE_MQ])*search->points[i]);
        if (!(factor > search->min_factor) || !isfinite(factor)) return PE_INVALID;
        if (!i) first_factor = factor;
    }
    const uint32_t instance = r->drive.instance;
    const uint32_t cause = r->drive.first_cause, event = r->drive.first_event;
    r->active.machine = machine;
    r->active.base.first_factor = first_factor;
    r->active.config.motor = motor;
    r->active.shift = record->shift;
    ++r->active.version;
    r->active.derived_version = r->active.version;
    static const PeCalState empty = {0};
    r->cal = empty;
    r->cal.pending = r->active;
    r->acquired = r->speed_due = false;
    r->counter = 0;
    r->start_us = now;
    Mtr_Ctrl_Init(&r->drive, instance, &r->active);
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
        q.base != r->active.version)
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
    PeCalState *cal = &r->cal;
    const PeCalibration *q = &cal->request;
    const PeDriveParam *active = &r->active;
    PeCalStatus result = PE_DENIED;
    /* QUEUED 独占请求槽。直到采用或终态，活动基准和请求内容均冻结。 */
    switch (q->action) {
    case PE_SAVE:
        result = PE_UNSUPPORTED;
        break;
    case PE_DISCARD:
        cal->pending = *active;
        result = PE_IDLE;
        break;
    case PE_DEFAULTS:
    case PE_EDIT: {
        cal->pending.derived_version = 0;
        if (q->action == PE_EDIT) {
            if (!isfinite(q->resistance) || q->resistance <= 0) break;
            for (unsigned i = 0; i < PE_AXES; ++i)
                if (!isfinite(q->kp.x[i]) || q->kp.x[i] < 0) goto finish;
            cal->pending = *active;
            cal->pending.machine.resistance = q->resistance;
            cal->pending.config.kp = q->kp;
        } else {
            cal->pending = *active;
            cal->pending.machine.resistance = MtrParam_Find(active->config.motor)->resistance;
            cal->pending.config.kp = ProductConfig_Default().kp;
        }
        cal->pending.gains.kp = cal->pending.config.kp;
        result = PE_IDLE;
        break;
    }
    case PE_APPLY:
        if (q->base == UINT32_MAX || r->drive.latched || r->drive.mode != PE_STANDBY ||
            !r->pwm.inhibited || cal->pending.version != q->base ||
            cal->pending.derived_version != q->base) break;
        /* 草稿中的电阻与四轴比例增益已完成校验和派生。 */
        cal->pending.version = cal->pending.derived_version = q->base + 1U;
        result = PE_READY;
        break;
    case PE_SPEED_RATE: {
        if (q->base == UINT32_MAX || r->drive.latched || r->drive.mode != PE_RUN ||
            r->drive.source != PE_SPEED || !speed_rate_only(q) ||
            !(q->speed_rate > 0 && q->speed_rate <= active->config.speed_rate)) break;
        /* 旧斜率的步长已有限，收紧只可能下溢。 */
        const float step = q->speed_rate*active->speed_period;
        if (step == 0) break;
        cal->pending = *active;
        cal->pending.config.speed_rate = q->speed_rate;
        cal->pending.speed_step = step;
        cal->pending.version = cal->pending.derived_version = q->base + 1U;
        result = PE_READY;
        break;
    }
    default:
        break;
    }
finish:
    cal->status = result;
    return result;
}

PeCalStatus pe_calibrate(PeDriveRte *r, PeCalibration q)
{
    const PeCalStatus result = pe_cal_request(r, q);
    return result == PE_QUEUED ? pe_cal_idle(r) : result;
}

static bool frame_valid(const PeDrive *s, const PeDriveInput *in)
{
    const PeAdcQuality *q = &in->adc;
    if (!CtrlSw_AdcMatches(s, in) || (s->adc_version &&
        (q->reason || q->received != 0xffU || q->saturated || q->low || q->high ||
         q->failed || q->bus_failed || q->bus_saturated))) return false;
    if (!in->position_valid || in->valid_mask != 63 || in->bus_mask != 3 ||
        !(in->mechanical >= 0 && in->mechanical < PE_TAU_F) ||
        !isfinite(in->Dc_Bus_Volt_Meas[0]) || !isfinite(in->Dc_Bus_Volt_Meas[1])) return false;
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
}

void pe_rte_inhibit(PeDriveRte *r, PeDriveOutput *out, uint32_t cause, uint32_t event)
{
    if (!r || !out) return;
    latch_fault(r, cause, event);
    out->faults |= r->drive.latched;
    out->mode = PE_FAILURE;
    out->waiting = false;
}

/* 形成软件命令。板级 ISR 在控制返回后才访问 ePWM。 */
static void submit(PeDriveRte *r, const PeWindowState *window, const PeActuation *a)
{
    /* permit 仅由同拍调节提交写入，资源窗口由调度者提供。 */
    if (!a->permit || window->available_mask != 63) return;
    pe_pwm_compare_prepared(&a->duty, &r->pwm);
    r->pwm.inhibited = false;
}

static void apply_ready(PeDriveRte *r, const PeDriveInput *in, uint32_t faults, uint32_t *version)
{
    PeCalState *cal = &r->cal;
    const PeDriveConfig *c = &r->active.config;
    const PeDriveCommand *cmd = &in->command;
    const PeCommonFltConfig *flt = &cal->pending.config.common_flt;
    const bool online = cal->request.action == PE_SPEED_RATE;
    /* READY 只由停机采用和在线斜率发布。服务及入口跳闸已在 faults 中。 */
    if (faults || r->drive.latched || !cmd->valid || !cmd->owner ||
        in->now_us - cmd->time_us >= c->command_us) goto denied;
    if (online) {
        if (r->drive.mode != PE_RUN || r->drive.source != PE_SPEED || cmd->source != PE_SPEED ||
            cmd->owner != r->drive.owner || !cmd->enable || cmd->reset ||
            !isfinite(cmd->target) || !pe_in_range(0, cmd->torque)) goto denied;
    } else if (r->drive.mode != PE_STANDBY || !in->inhibited || cmd->enable) goto denied;
    if (r->acquired && !frame_valid(&r->drive, in)) goto denied;
    for (int i = 0; i < 6; ++i)
        if (fabsf(in->phase.x[i]) >= c->release) goto denied;
    /* 只核对候选版的采用条件，不推进活动版的母线保护计时。 */
    for (int j = 0; j < 2; ++j)
        if (in->Dc_Bus_Volt_Meas[j] <= flt->Dc_Bus_Under_Volt ||
            in->Dc_Bus_Volt_Meas[j] >= flt->Dc_Bus_Over_Volt) goto denied;
    /* 只在速度任务本来就要执行时采用新斜率。沿用拍初斜坡和积分，不补调。 */
    if (online && r->counter != c->speed_phase) return;
    r->active = cal->pending;
    r->drive.param.version = r->active.version;
    *version = r->active.version;
    cal->applied_event = in->event;
    cal->status = PE_APPLIED;
    return;
denied:
    cal->status = PE_DENIED;
}

/* 准入只产生两项可能覆盖原帧的值。保留来帧的错误版本，不能用活动版本掩盖它。 */
typedef struct {
    uint32_t version;
    bool reset_authorized;
} PeFrameStamp;

static const PeDriveOutput empty_output = {0};

static PeStatus admit(PeDriveRte *r, const PeDriveInput *in, const PeWindowState *w,
                      PeDriveOutput *out, PeFrameStamp *stamp, PeMotorPath path)
{
    const PeDriveConfig *c = &r->active.config;
    uint32_t faults = in->trip_mask ? PE_F_TRIP : 0;
    if (path == PE_PATH_FRAME) {
        if (in->instance != r->drive.instance || in->version != r->active.version)
            faults |= PE_F_COMMAND;
        if (!in->service_released) faults |= PE_F_SERVICE;
    }
    const bool duplicate = r->acquired && in->event == r->event;
    const bool local_late = path == PE_PATH_ACTIVE && c->period_us > c->prediction_us;
    if (path == PE_PATH_ACTIVE && r->acquired && !duplicate && !local_late) {
        /* 本地续拍必进 ASW。先撤销请求，未执行阶段的观测由该阶段清零。 */
        out->request = empty_output.request;
        out->command.valid = false;
        out->speed_feedback = 0;
        out->speed_called = out->loop_called = out->waiting = out->limited = false;
    } else {
        *out = empty_output;
    }
    /* 只把本拍输入的故障交给 ASW，外部窗口原因仍按原顺序锁存。 */
    out->faults = faults;
    faults |= w->faults;
    if (duplicate) {
        if (faults) {
            if (r->cal.status == PE_READY) r->cal.status = PE_DENIED;
            pe_rte_inhibit(r, out, faults, in->event);
        }
        return PE_DUPLICATE;
    }
    r->pwm.inhibited = true;
    if (!r->acquired) {
        const bool complete = path == PE_PATH_ACTIVE ?
            in->bus_mask == 3 && in->position_valid &&
            in->adc.received == 0xffU && !in->adc.failed && !in->adc.saturated &&
            !in->adc.low && !in->adc.high :
            in->present && in->now_us - in->time.position_us < c->period_us &&
            in->now_us - in->time.sample_us[0] < c->period_us &&
            in->now_us - in->time.sample_us[1] < c->period_us && frame_valid(&r->drive, in);
        /* 首帧前尚无 ASW 调用。故障后只接受另一次禁用、健康且授权的新复位沿。 */
        if (r->drive.latched) {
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
            pe_rte_inhibit(r, out, faults, in->event);
            return PE_REJECTED;
        }
        if (!complete || !in->inhibited) {
            out->mode = PE_SLEEP;
            out->waiting = true;
            return PE_WAIT;
        }
    } else {
        if (!in->present) faults |= PE_F_FRAME;
        if (path == PE_PATH_FRAME) {
            /* 只有外帧携带独立采样号。本地原码取数成功后才自增，不能据此识别漏采。 */
            if (in->sample != r->sample + 1U) faults |= PE_F_FRAME;
            for (int j = 0; j < 2; ++j)
                if (in->now_us - in->time.sample_us[j] >= c->period_us) faults |= PE_F_FRAME;
            if (in->now_us - in->time.position_us >= c->period_us) faults |= PE_F_MOTION;
        }
    }
    if (path == PE_PATH_ACTIVE ? local_late :
        (in->time.clock != r->clock || w->clock != r->clock || in->time.load_id != w->load_id ||
         in->time.load_us == in->now_us || in->time.load_us - in->now_us > c->prediction_us)) {
        if (faults) pe_rte_inhibit(r, out, faults, in->event);
        return PE_REJECTED;
    }
    r->sample = in->sample;
    r->event = in->event;
    stamp->version = in->version;
    if (r->cal.status == PE_READY) apply_ready(r, in, faults, &stamp->version);
    r->acquired = true;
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
    if (!r || !r->initialized || !input || !w || !out || !prepared) {
        if (out) *out = empty_output;
        if (r && r->initialized) r->pwm.inhibited = true;
        return PE_INVALID;
    }
    const PeStatus ready = admit(r, input, w, out, &stamp, PE_PATH_FRAME);
    if (ready == PE_OK) {
        out->faults = 0;
        prepare_frame(prepared, input, &stamp);
    }
    return ready;
}

PeStatus pe_rte_finish(PeDriveRte *r, const PeDriveInput *in, const PeWindowState *w,
                       PeDriveOutput *out, PeStatus status)
{
    (void)in;
    if (status != PE_OK) return status;
    if (!out->faults) submit(r, w, &out->request);
    return PE_OK;
}

/* 仅切版或撤销复位授权时生成私有帧。正常拍不分配副本。 */
static PeStatus execute_adjusted(PeDriveRte *r, const PeDriveInput *input,
                                 PeDriveOutput *out, const PeFrameStamp *stamp, PeMotorPath path)
{
    PeDriveInput in;
    prepare_frame(&in, input, stamp);
    return CtrlSw_ExecActive(&r->drive, &r->active, &in, r->speed_due, out, path);
}

PeStatus Rte_Execute(PeDriveRte *r, const PeDriveInput *in, const PeWindowState *w,
                     PeDriveOutput *out, PeMotorPath path)
{
    PeFrameStamp stamp;
    const PeStatus ready = admit(r, in, w, out, &stamp, path);
    if (ready != PE_OK) return ready;
    const PeStatus status = stamp.version != in->version || stamp.reset_authorized != in->reset_authorized ?
        execute_adjusted(r, in, out, &stamp, path) :
        CtrlSw_ExecActive(&r->drive, &r->active, in, r->speed_due, out, path);
    return pe_rte_finish(r, in, w, out, status);
}

PeStatus pe_rte_fast_step(PeDriveRte *r, const PeDriveInput *input,
                          const PeWindowState *w, PeDriveOutput *out)
{
    if (!r || !r->initialized || !input || !w || !out) {
        if (out) *out = empty_output;
        if (r && r->initialized) r->pwm.inhibited = true;
        return PE_INVALID;
    }
    return Rte_Execute(r, input, w, out, PE_PATH_FRAME);
}
