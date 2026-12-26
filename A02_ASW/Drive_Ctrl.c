/* SPDX-License-Identifier: Apache-2.0 */
#include "Drive_Ctrl_Internal.h"
#include "Flt_Diag_Internal.h"
#include <math.h>

PeStatus CtrlSw_Init(PeDrive *s, uint32_t instance, const PeDriveParam *p)
{
    if (!s) return PE_INVALID;
    if (!instance || !p || !p->version || p->derived_version != p->version ||
        !pe_machine_valid(&p->machine) || !MtrParam_Find(p->config.motor)) {
        static const PeDrive invalid = {.latched = PE_F_CONFIG};
        *s = invalid;
        return PE_INVALID;
    }
    Mtr_Ctrl_Init(s, instance, p);
    return PE_OK;
}

void Mtr_Ctrl_Init(PeDrive *s, uint32_t instance, const PeDriveParam *p)
{
    static const PeDrive initial = {0};
    *s = initial;
    s->instance = instance;
    s->param = (PeParamPermit){instance, p->version, p->config.motor, true};
    s->mode = PE_SLEEP;
}

bool CtrlSw_ParamValid(const PeDrive *s, const PeDriveParam *p)
{
    return s && p && s->param.valid && s->instance && p->version &&
           s->param.instance == s->instance && s->param.motor == p->config.motor &&
           s->param.version == p->version && p->derived_version == p->version;
}

static void change_mode(PeDrive *s, PeDriveMode mode, uint32_t now)
{
    s->mode = mode;
    s->entered_us = now;
}

bool CtrlSw_AdcMatches(const PeDrive *s, const PeDriveInput *in)
{
    const PeAdcQuality *q = &in->adc;
    if (!s->adc_version) return !q->version;
    return q->version == s->adc_version && q->instance == s->instance &&
           q->instance == in->instance && q->event == in->event && q->sample == in->sample &&
           q->time_us == in->time.sample_us[0] && q->time_us == in->time.sample_us[1] &&
           (!s->adc_seen || q->sample != s->adc_sample);
}

static uint32_t check_feedback(PeDrive *s, const PeDriveParam *p, const PeDriveInput *in,
                               PeMotion *motion, bool *healthy)
{
    const PeDriveConfig *c = &p->config;
    uint32_t faults = 0;
    const PeAdcQuality *q = &in->adc;
    const bool raw = s->adc_version != 0 || q->version != 0;
    const bool matched = !raw || (in->present && CtrlSw_AdcMatches(s, in));
    if (!matched) faults |= PE_F_FRAME;
    if (raw && matched) {
        s->adc_sample = in->sample;
        s->adc_seen = true;
    }
    /* 工程量入口以既有有效位声明质量。原码入口还须核对同帧证据，坏相不屏蔽好相。 */
    const uint16_t usable = !matched || (raw && q->reason) ? 0U : in->valid_mask;
    const uint16_t currents = raw ? (uint16_t)(usable & q->received &
        ~(q->failed | q->saturated | q->low | q->high)) : usable;
    const uint16_t buses = !matched || (raw && q->reason) ? 0U :
        (raw ? (uint16_t)(in->bus_mask & ~(q->bus_failed | q->bus_saturated)) : in->bus_mask);
    if (!in->service_released) faults |= PE_F_SERVICE;
    if (in->trip_mask) {
        s->trip_bridge |= in->trip_mask;
        faults |= PE_F_TRIP;
    }
    if (!in->present) faults |= PE_F_FRAME;
    if (in->instance != s->instance || in->version != p->version) faults |= PE_F_COMMAND;
    if (buses != 3) faults |= PE_F_BUS;
    for (int j = 0; j < 2; ++j) {
        if (!(buses & (1U << j))) continue;
        if (!isfinite(in->dc[j])) faults |= PE_F_BUS;
        else if (in->dc[j] <= c->bridge[j].dc_min) faults |= PE_F_UNDER;
        else if (in->dc[j] >= c->dc_high) faults |= PE_F_OVER;
    }
    if (currents != 63) faults |= PE_F_SENSOR;
    const bool calibrating = raw ? !q->offsets_ready : !in->offsets_ok &&
        (s->mode == PE_SLEEP || s->mode == PE_INIT || s->mode == PE_CALIB);
    if (raw && calibrating && (s->mode == PE_RUN || s->mode == PE_BOOTSTRAP ||
                               s->mode == PE_STANDBY)) faults |= PE_F_CONFIG;
    /* 同一桥共用采样时刻，故障位和计时器仍按 ABC、UVW 六相独立维护。 */
    for (unsigned j = 0; j < 2; ++j) {
        for (unsigned k = 0; k < 3; ++k) {
            const unsigned i = 3U*j + k;
            const uint16_t bit = (uint16_t)(1U << i);
            const float amp = fabsf(in->phase.x[i]);
            const bool valid = in->present && (currents & bit) &&
                               in->identity[i] == i && isfinite(amp);
            if (!valid) {
                faults |= PE_F_SENSOR;
                s->bad_phase |= bit;
            }
            /* 未校正的电流不累计过流或恢复证据。 */
            if (calibrating && valid) {
                *healthy = false;
                continue;
            }
            PeEvidence sample;
            sample.kind = valid ? PE_NEW : PE_BREAK;
            sample.tick = in->time.sample_us[j];
            sample.trip = valid && amp >= c->sustained;
            sample.healthy = valid && amp < c->release && (!raw || (q->recovery & bit));
            sample.detect = sample.recover = true;
            sample.gap_before = false;
            sample.force_trip = valid && amp >= c->instant;
            Flt_Prot_Step(&s->phase[i], &sample, c->on_us, c->off_us);
            if (s->phase[i].confirmed) {
                faults |= PE_F_PHASE;
                s->over_phase |= bit;
            }
            *healthy &= s->phase[i].release_ok;
        }
    }
    if (!in->position_valid || !in->present ||
        !MotionFbk_Upd(&s->motion, p, in->mechanical, in->time.position_us, motion)) {
        faults |= PE_F_MOTION;
        s->motion = (PeMotionState){0};
    } else if (fabsf(motion->rpm) >= c->rpm_max) faults |= PE_F_SPEED;
    return faults;
}

static bool valid_command(const PeDriveCommand *cmd)
{
    if (!pe_in_range(0, cmd->torque)) return false;
    if (cmd->source == PE_DIRECT)
        return cmd->direct_authorized && isfinite(cmd->direct.d) && isfinite(cmd->direct.q);
    return (cmd->source == PE_SPEED || cmd->source == PE_TORQUE) && isfinite(cmd->target);
}

/* 重复读同源有效命令可以保持，但不能生成第二个沿或刷新年龄。 */
static bool command_edges(PeEdges *e, const PeDriveCommand *cmd, bool fresh,
                          bool *start, bool *reset)
{
    if (!fresh || !cmd->owner) {
        *e = (PeEdges){0};
        return false;
    }
    const bool same_owner = e->owner == cmd->owner;
    if (same_owner && e->seen) {
        const uint32_t delta = cmd->sequence - e->sequence;
        if (!delta) {
            const PeDriveCommand *old = &e->command;
            /* 只接受完全相同的保持值。同号换目标或刷新时刻都不是新命令。 */
            const bool same = old->time_us == cmd->time_us && old->enable == cmd->enable &&
                old->reset == cmd->reset && old->source == cmd->source &&
                old->torque.low == cmd->torque.low && old->torque.high == cmd->torque.high &&
                (cmd->source == PE_DIRECT ?
                    (old->direct_authorized == cmd->direct_authorized &&
                     old->direct.d == cmd->direct.d && old->direct.q == cmd->direct.q) :
                    old->target == cmd->target);
            if (!same) e->low_enable = e->low_reset = false;
            return same;
        }
        if (delta > UINT32_MAX/2U) {
            e->low_enable = e->low_reset = false;
            return false;
        }
    }
    *start = same_owner && e->low_enable && cmd->enable;
    *reset = same_owner && e->low_reset && cmd->reset;
    e->owner = cmd->owner;
    e->sequence = cmd->sequence;
    e->seen = true;
    e->low_enable = !cmd->enable;
    e->low_reset = !cmd->reset;
    e->command = *cmd;
    return true;
}

static void update_boot(PeDrive *s, const PeDriveConfig *c, const PeDriveInput *in,
                        bool stop, uint32_t *faults)
{
    PeBootstrap *b = &s->boot;
    const bool match = in->bootstrap_id == b->id;
    const uint32_t now = in->now_us;
    b->cancelled |= stop;
    if (pe_fault_timeout(now, s->entered_us, c->total_us) ||
        (b->exiting && pe_fault_timeout(now, b->exit_us, c->exit_us))) {
        *faults |= PE_F_TIMEOUT;
    } else if (b->exiting) {
        if (match && in->exited_mask == 3 && in->inhibited)
            change_mode(s, b->cancelled ? PE_STANDBY : PE_RUN, now);
    } else {
        if (!match || in->charging_mask != 3) b->charging = false;
        else if (!b->charging) {
            b->charging = true;
            b->start_us = now;
        }
        if (stop || (b->charging && pe_fault_timeout(now, b->start_us, c->charge_us))) {
            b->exiting = true;
            b->exit_us = now;
        }
    }
}

static void update_state(PeDrive *s, const PeDriveConfig *c, const PeDriveInput *in,
                         bool healthy, PeDriveOutput *out, bool paired)
{
    const PeDriveCommand *cmd = &in->command;
    const uint32_t now = in->now_us;
    bool start = false, reset = false;
    const bool fresh = cmd->valid && now - cmd->time_us < c->command_us;
    const bool link = command_edges(&s->edges, cmd, fresh, &start, &reset);
    const bool active = s->mode == PE_RUN || s->mode == PE_BOOTSTRAP;
    const bool stop = !cmd->enable || cmd->reset || s->owner != cmd->owner ||
                      s->source != cmd->source;
    if (active && !link) out->faults |= PE_F_LINK;
    if (active && !stop && !valid_command(cmd)) out->faults |= PE_F_COMMAND;
    const bool startup = s->mode == PE_INIT || s->mode == PE_CALIB;
    const uint32_t limit = startup && c->startup_timeout_us ? c->startup_timeout_us : c->timeout_us;
    if ((startup || (s->mode == PE_RUN && !s->published)) &&
        pe_fault_timeout(now, s->entered_us, limit)) out->faults |= PE_F_TIMEOUT;
    if (s->latched || out->faults) {
        if (s->mode == PE_FAILURE && !out->faults && healthy && link && reset &&
            !cmd->enable && in->reset_authorized && in->inhibited &&
            !(s->latched & (PE_F_CONFIG | PE_F_SERVICE))) {
            s->latched = 0;
            s->edges = (PeEdges){0};
            change_mode(s, PE_INIT, now);
        } else {
            if (s->mode != PE_FAILURE || out->faults) s->edges.low_reset = false;
            change_mode(s, PE_FAILURE, now);
        }
        return;
    }
    switch (s->mode) {
    case PE_SLEEP:
        change_mode(s, PE_INIT, now);
        break;
    case PE_INIT:
        if (in->self_test_ok && in->inhibited) change_mode(s, PE_CALIB, now);
        break;
    case PE_CALIB:
        if (in->offsets_ok && in->inhibited) change_mode(s, PE_STANDBY, now);
        break;
    case PE_STANDBY:
        if (link && start && !cmd->reset && in->inhibited && out->motion.ready &&
            valid_command(cmd) && (cmd->source == PE_DIRECT ?
            (cmd->direct.d != 0 || cmd->direct.q != 0) : cmd->target != 0)) {
            /* 独立入口已经配对。受控路径仅在申请启动时消费已发布的许可。 */
            if (!paired && !s->param.valid) {
                out->faults |= PE_F_CONFIG;
                break;
            }
            s->owner = cmd->owner;
            s->source = cmd->source;
            s->boot = (PeBootstrap){0};
            if (c->bootstrap) s->boot.id = in->event;
            change_mode(s, c->bootstrap ? PE_BOOTSTRAP : PE_RUN, now);
        }
        break;
    case PE_BOOTSTRAP:
        update_boot(s, c, in, stop, &out->faults);
        break;
    case PE_RUN:
        if (stop) change_mode(s, PE_STANDBY, now);
        break;
    default:
        out->faults |= PE_F_CONFIG;
        break;
    }
    if (out->faults) change_mode(s, PE_FAILURE, now);
}

static PeStatus execute_control(PeDrive *s, const PeDriveParam *p, const PeDriveInput *in,
                                bool speed_due, PeDriveOutput *out, bool prepared)
{
    static const PeDriveOutput empty = {0};
    /* 同步路径的对象与身份由 admit 保证。独立入口仍须清空无效输出。 */
    bool mismatch = false;
    if (!prepared) {
        if (!out) return PE_INVALID;
        mismatch = !CtrlSw_ParamValid(s, p);
        if (!in || (mismatch && (!s || !p || !s->instance || !p->version))) {
            *out = empty;
            return PE_INVALID;
        }
    }
    *out = empty;
    const float old_rpm = s->motion.rpm.value;
    const bool healthy = CtrlSw_Check(s, p, in, out);
    if (prepared) {
        CtrlSw_State(s, p, in, healthy, out);
    } else {
        if (mismatch) out->faults |= PE_F_CONFIG;
        update_state(s, &p->config, in, healthy, out, true);
        out->faults |= s->latched;
    }
    MtrCtrl_Run(s, p, in, speed_due, old_rpm, out,
                prepared ? PE_PATH_ACTIVE : PE_PATH_FRAME);
    CtrlSw_Latch(s, in, out);
    return PE_OK;
}

PeStatus CtrlSw_Exec(PeDrive *s, const PeDriveParam *p, const PeDriveInput *in,
                     bool speed_due, PeDriveOutput *out)
{
    return execute_control(s, p, in, speed_due, out, false);
}

PeStatus CtrlSw_ExecActive(PeDrive *s, const PeDriveParam *p, const PeDriveInput *in,
                           bool speed_due, PeDriveOutput *out)
{
    return execute_control(s, p, in, speed_due, out, true);
}

bool CtrlSw_Check(PeDrive *s, const PeDriveParam *p, const PeDriveInput *in, PeDriveOutput *out)
{
    bool healthy = true;
    out->faults = check_feedback(s, p, in, &out->motion, &healthy);
    return healthy;
}

void CtrlSw_State(PeDrive *s, const PeDriveParam *p, const PeDriveInput *in,
                  bool healthy, PeDriveOutput *out)
{
    update_state(s, &p->config, in, healthy, out, false);
    out->faults |= s->latched;
}

void CtrlSw_Latch(PeDrive *s, const PeDriveInput *in, PeDriveOutput *out)
{
    if (out->faults && !s->first_cause) {
        s->first_cause = out->faults;
        s->first_event = in->event;
    }
    s->latched |= out->faults;
    out->mode = out->faults ? PE_FAILURE : s->mode;
}
