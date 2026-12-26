/* SPDX-License-Identifier: Apache-2.0 */
#include "pe_drive_internal.h"
#include "pe_dtp_internal.h"
#include "pe_pi.h"
#include <math.h>
#include <stddef.h>

bool MotionFbk_Upd(PeMotionState *s, const PeDriveParam *p, float mechanical,
                   uint32_t time_us, PeMotion *out)
{
    if (!s || !p || !out || !(mechanical >= 0 && mechanical < PE_TAU_F)) return false;
    PeMotion value = {0};
    value.angle = pe_angle_wrap(mechanical*p->machine.pairs + p->config.zero);
    if (!isfinite(value.angle)) return false;
    if (s->started) {
        const uint32_t elapsed = time_us - s->time_us;
        float delta = mechanical - s->angle;
        if (delta > PE_PI_F) delta -= PE_TAU_F;
        if (delta < -PE_PI_F) delta += PE_TAU_F;
        if (elapsed != p->config.period_us || fabsf(delta) > p->config.max_step) return false;
        /* 两个消费者共用本拍机械角速度，乘周期倒数会改变单精度舍入。 */
        const float mechanical_speed = delta/p->period;
        value.omega = mechanical_speed*p->machine.pairs;
        PeScalar rpm = pe_lpf_step(mechanical_speed*PE_RAD_S_TO_RPM_F, p->alpha, &s->rpm);
        if (!rpm.valid || !isfinite(value.omega)) return false;
        value.rpm = rpm.value;
        value.ready = true;
    }
    s->started = true;
    s->angle = mechanical;
    s->time_us = time_us;
    *out = value;
    return true;
}

/* 允许跨 uint32_t 回绕，要求各时刻在同一局部时间窗。 */
static bool angle_at(uint32_t time, uint32_t origin, uint32_t bound, PeMotion m,
                     float shift, float *angle)
{
    const uint32_t ahead = time - origin, behind = origin - time;
    if (ahead > bound && behind > bound) return false;
    const float dt = ahead <= bound ? (float)ahead : -(float)behind;
    *angle = pe_angle_wrap(m.angle + m.omega*(dt*1e-6f) - shift);
    return isfinite(*angle);
}

bool PhaseAngle_Calc(const PeDriveParam *p, const PeTiming *t, PeMotion motion, PeAngles *out)
{
    if (!p || !t || !out || !motion.ready) return false;
    const uint32_t bound = p->config.prediction_us;
    if ((t->sample_us[1] - t->sample_us[0] > p->config.skew_us) &&
        (t->sample_us[0] - t->sample_us[1] > p->config.skew_us)) return false;
    PeAngles angles;
    for (int j = 0; j < 2; ++j) {
        const float shift = j ? p->shift : 0;
        if (t->center_us[j] - t->load_us > bound ||
            !angle_at(t->sample_us[j], t->position_us, bound, motion, shift, &angles.sample[j]) ||
            !angle_at(t->center_us[j], t->position_us, bound, motion, shift, &angles.center[j]))
            return false;
    }
    *out = angles;
    return true;
}

static bool speed_step(PeSpeed *s, const PeDriveParam *p, const PeDriveInput *in,
                       PeRange limits, float old_rpm)
{
    if (!isfinite(old_rpm)) return false;
    const PeDriveConfig *c = &p->config;
    PeSpeed next = *s;
    PeScalar ramp = pe_ramp_step(in->command.target, (PeRange){-c->rpm_max, c->rpm_max},
                                 c->speed_rate, c->speed_rate, p->speed_period, &next.ramp);
    if (!ramp.valid) return false;
    const float error = ramp.value - old_rpm;
    if (limits.low == limits.high) {
        next.torque = 0;
        next.limited = true;
    } else {
        if (!pe_pi_step(error, c->speed_kp, p->speed_ki_ts, limits.low, limits.high,
                        s->integral, &next.torque, &next.integral)) return false;
        next.limited = ramp.limited || next.torque != c->speed_kp*error + s->integral;
    }
    next.valid = true;
    next.event = in->event;
    next.time_us = in->now_us;
    *s = next;
    return true;
}

bool SpdCtrl_Exec(PeSpeed *s, const PeDriveParam *p, const PeDriveInput *in,
                  PeRange limits, float old_rpm)
{
    return s && p && in && pe_in_range(0, limits) && speed_step(s, p, in, limits, old_rpm);
}

static bool torque_step(PeSpeed *s, const PeDriveParam *p, PeRange limits,
                        float request, float *torque)
{
    const float rate = p->config.torque_rate;
    const PeScalar value = rate > 0 ?
        pe_ramp_step(request, limits, rate, rate, p->period, &s->torque_ramp) :
        pe_limit(request, limits);
    if (!value.valid) return false;
    *torque = value.value;
    return true;
}

bool TrqCmd_Exec(PeSpeed *s, const PeDriveParam *p, PeRange limits,
                 float request, float *torque)
{
    return s && p && torque && pe_in_range(0, limits) &&
           torque_step(s, p, limits, request, torque);
}

/* 两个区间已分别确认有限且含零。交集可以退化为合法的零转矩。 */
static PeRange intersect_torque(const PeDriveParam *p, const PeDriveInput *in)
{
    const PeRange hard = p->config.search.torque, cmd = in->command.torque;
    return (PeRange){fmaxf(hard.low, cmd.low), fminf(hard.high, cmd.high)};
}

static void read_bridges(const PeDriveParam *p, const PeDriveInput *in, PeBridge b[2])
{
    for (int j = 0; j < 2; ++j) {
        b[j] = p->config.bridge[j];
        b[j].dc = in->dc[j];
    }
}

static bool current_command(const PeDriveParam *p, const PeDriveInput *in, PeMotion motion,
                            PeSpeed *s, PeCurrentCommand *out, const PeRange *prepared)
{
    static const PeCurrentCommand empty = {0};
    if (!prepared) *out = empty;
    if ((!prepared && (!p || !in || !s)) || !motion.ready || !in->command.valid ||
        !in->instance || !in->command.owner || in->version != p->version ||
        in->bus_mask != 3 || in->now_us - in->command.time_us >= p->config.command_us)
        return false;
    PeBridge bridge[2];
    read_bridges(p, in, bridge);
    const PeDriveCommand *cmd = &in->command;
    if (!prepared && (!pe_in_range(0, cmd->torque) || !pe_in_range(0, p->config.search.torque)))
        return false;
    const PeRange limits = prepared ? *prepared : intersect_torque(p, in);
    uint32_t origin = in->event;
    float torque = 0, request = 0;
    const PeDq *direct = NULL;
    if (cmd->source == PE_DIRECT) {
        if (!cmd->direct_authorized) return false;
        direct = &cmd->direct;
    } else {
        if (cmd->source == PE_SPEED) {
            if (!s->valid || in->now_us - s->time_us >= p->config.command_us) return false;
            request = s->torque;
            origin = s->event;
        } else if (cmd->source == PE_TORQUE) request = cmd->target;
        else return false;
        if (!torque_step(s, p, limits, request, &torque)) return false;
    }
    /* 求解器在整组检查成功后才写 point。其余字段随后一次发布。 */
    const bool ok = prepared ?
        pe_command_prepared(&p->machine, &p->config.search, limits, bridge, motion.omega,
                            motion.angle, torque, direct, &out->point) :
        pe_current_command_in_range(&p->machine, &p->config.search, limits, bridge, motion.omega,
                                    motion.angle, torque, direct, &out->point);
    if (!ok) return false;
    out->point.derated |= torque != request;
    out->torque_read = request;
    out->origin = origin;
    out->event = in->event;
    out->instance = in->instance;
    out->version = p->version;
    out->valid = true;
    return true;
}

bool CurCmdGen_Exec(const PeDriveParam *p, const PeDriveInput *in, PeMotion motion,
                    PeSpeed *s, PeCurrentCommand *out)
{
    return out && current_command(p, in, motion, s, out, NULL);
}

static bool Cur_Ctrl_Check(const PeCurrentState *s, const PeDriveParam *p, const PeDriveInput *in,
                           PeGate gate, PeDriveOutput *out)
{
    out->request.event = in->event;
    out->request.instance = in->instance;
    out->request.version = p->version;
    out->old = s->integral;
    if (in->valid_mask != 63) out->faults |= PE_F_SENSOR;
    if (in->bus_mask != 3) out->faults |= PE_F_BUS;
    if (!out->faults && gate == PE_GATE_BOOT) {
        if (p->config.bootstrap) out->request.gate = PE_GATE_BOOT;
        else out->faults |= PE_F_CONFIG;
    }
    if (!out->faults && gate == PE_GATE_PWM) {
        const PeCurrentCommand *cmd = &out->command;
        if (s->unresolved) {
            /* 未选择联合限幅积分律，不能把任一候选当成下一拍初值。 */
            out->unresolved = true;
            out->faults |= PE_F_CONTROL;
        } else if (!out->waiting && (!cmd->valid || cmd->instance != in->instance ||
                   cmd->version != p->version || in->version != p->version ||
                   cmd->event != in->event || !isfinite(cmd->point.current.x[0]) ||
                   !isfinite(cmd->point.current.x[1]) || !isfinite(cmd->point.current.x[2]) ||
                   !isfinite(cmd->point.current.x[3]))) out->faults |= PE_F_COMMAND;
    }
    return gate == PE_GATE_PWM && !out->faults;
}

bool CurCtrl_Begin(const PeCurrentState *s, const PeDriveParam *p, const PeDriveInput *in,
                   PeGate gate, PeDriveOutput *out)
{
    static const PeActuation idle = {0};
    out->request = idle;
    out->loop_called = out->unresolved = false;
    if (gate != PE_GATE_PWM && gate != PE_GATE_BOOT && gate != PE_GATE_OFF)
        out->faults |= PE_F_COMMAND;
    if (in->trip_mask) out->faults |= PE_F_TRIP;
    return Cur_Ctrl_Check(s, p, in, gate, out);
}

void CurCtrl_Commit(PeCurrentState *s, const PeDriveInput *in, PeGate gate, PeDriveOutput *out)
{
    static const PeCurrentState idle = {0};
    if (out->faults || gate != PE_GATE_PWM) {
        *s = idle;
        return;
    }
    PeCurrentState next = {0};
    next.previous = true;
    if (out->loop_called) {
        PeActuation *request = &out->request;
        request->gate = PE_GATE_PWM;
        request->load_id = in->time.load_id;
        request->clock = in->time.clock;
        request->duty = out->modulation.duty;
        request->permit = request->valid = true;
        out->limited |= out->control.limited != 0;
        if (out->modulation.scale == 1) next.integral = out->control.next;
        else {
            out->limited = out->unresolved = true;
            next.unresolved = true;
        }
    }
    *s = next;
}

static void current_loop(PeCurrentState *s, const PeDriveParam *p, const PeDriveInput *in,
                         PeGate gate, PeDriveOutput *out, bool prepared)
{
    const bool run = prepared ? Cur_Ctrl_Check(s, p, in, gate, out) :
                                CurCtrl_Begin(s, p, in, gate, out);
    if (run) {
        PeAngles angle;
        if (!PhaseAngle_Calc(p, &in->time, out->motion, &angle)) gate = PE_GATE_OFF;
        else if (!pe_phase_to_axes(&in->phase, angle.sample, &out->feedback)) out->faults |= PE_F_SENSOR;
        else if (s->previous && !out->waiting) {
            PePhases voltage;
            PeBridge bridge[2];
            read_bridges(p, in, bridge);
            out->loop_called = true;
            const PeAxes *ref = &out->command.point.current;
            const bool regulated = prepared ?
                pe_current_prepared(&p->machine, &p->gains, ref, &out->feedback,
                                    out->motion.omega, &s->integral, &out->control) :
                pe_current_step_ref(&p->machine, &p->gains, ref, &out->feedback,
                                    out->motion.omega, &s->integral, &out->control);
            if (!regulated || !pe_axes_to_phase(&out->control.voltage, angle.center, &voltage) ||
                !(prepared ? pe_modulate_prepared(&voltage, bridge, &out->modulation) :
                             pe_modulate(&voltage, bridge, &out->modulation)))
                out->faults |= PE_F_CONTROL;
        }
    }
    CurCtrl_Commit(s, in, gate, out);
}

void CurCtrl_Exec(PeCurrentState *s, const PeDriveParam *p, const PeDriveInput *in,
                  PeGate gate, PeDriveOutput *out)
{
    current_loop(s, p, in, gate, out, false);
}

static PeGate speed_gate(PeDrive *s, const PeDriveParam *p, const PeDriveInput *in,
                         bool speed_due, float old_rpm, PeDriveOutput *out,
                         const PeRange *prepared)
{
    PeGate gate = PE_GATE_OFF;
    if (s->mode == PE_BOOTSTRAP && !s->boot.exiting) gate = PE_GATE_BOOT;
    if (s->mode == PE_RUN && !out->faults) {
        gate = PE_GATE_PWM;
        if (s->source == PE_SPEED) {
            if (speed_due) {
                out->speed_called = true;
                out->speed_feedback = old_rpm;
                if (prepared) {
                    if (!speed_step(&s->speed, p, in, *prepared, old_rpm)) out->faults |= PE_F_COMMAND;
                } else if (!pe_in_range(0, in->command.torque) ||
                           !SpdCtrl_Exec(&s->speed, p, in, intersect_torque(p, in), old_rpm))
                    out->faults |= PE_F_COMMAND;
            } else if (!s->published && !s->speed.valid) out->waiting = true;
        }
    }
    return gate;
}

PeGate MtrCtrl_Speed(PeDrive *s, const PeDriveParam *p, const PeDriveInput *in,
                     bool speed_due, float old_rpm, PeDriveOutput *out)
{
    return speed_gate(s, p, in, speed_due, old_rpm, out, NULL);
}

static void publish_command(PeDrive *s, const PeDriveParam *p, const PeDriveInput *in,
                            PeGate gate, PeDriveOutput *out, const PeRange *prepared)
{
    if (gate == PE_GATE_PWM && !out->faults && !out->waiting) {
        if (!current_command(p, in, out->motion, &s->speed, &out->command, prepared))
            out->faults |= PE_F_COMMAND;
        else {
            s->published = true;
            out->limited = s->speed.limited || out->command.point.derated ||
                           out->command.point.injection_removed;
        }
    }
}

void MtrCtrl_Command(PeDrive *s, const PeDriveParam *p, const PeDriveInput *in,
                     PeGate gate, PeDriveOutput *out)
{
    publish_command(s, p, in, gate, out, NULL);
}

void MtrCtrl_Finish(PeDrive *s, PeGate gate, PeDriveOutput *out)
{
    out->request.bootstrap_id = s->boot.id;
    if (gate != PE_GATE_PWM || out->faults) {
        static const PeSpeed stopped = {0};
        s->speed = stopped;
        s->published = false;
        out->command.valid = false;
    }
}

void MtrCtrl_Exec(PeDrive *s, const PeDriveParam *p, const PeDriveInput *in,
                  bool speed_due, float old_rpm, PeDriveOutput *out)
{
    MtrCtrl_Run(s, p, in, speed_due, old_rpm, out, false);
}

void MtrCtrl_Run(PeDrive *s, const PeDriveParam *p, const PeDriveInput *in,
                 bool speed_due, float old_rpm, PeDriveOutput *out, bool prepared)
{
    /* 仅在 InvState 已接受本拍命令后复用交集。独立单元仍检查外部参数。 */
    PeRange limits;
    const PeRange *shared = NULL;
    if (prepared && s->mode == PE_RUN && !out->faults) {
        limits = intersect_torque(p, in);
        shared = &limits;
    }
    const PeGate gate = speed_gate(s, p, in, speed_due, old_rpm, out, shared);
    publish_command(s, p, in, gate, out, shared);
    current_loop(&s->current, p, in, gate, out, prepared);
    MtrCtrl_Finish(s, gate, out);
}
