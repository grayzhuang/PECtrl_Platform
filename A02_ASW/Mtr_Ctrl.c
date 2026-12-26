/* SPDX-License-Identifier: Apache-2.0 */
#include "Drive_Ctrl_Internal.h"
#include "DTP_Ctrl_Internal.h"
#include "PI_Reg_Internal.h"
#include <math.h>
#include <stddef.h>

bool MotionFbk_Upd(PeMotionState *s, const PeDriveParam *p, float mechanical,
                   uint32_t time_us, PeMotion *out)
{
    if (!(mechanical >= 0 && mechanical < PE_TAU_F)) return false;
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
        /* 系数已在构建时确认。新转速和滤波结果有效后再一起提交。 */
        const float rpm = mechanical_speed*PE_RAD_S_TO_RPM_F;
        value.rpm = s->rpm.valid && p->alpha < 1 ?
                    s->rpm.value + p->alpha*(rpm - s->rpm.value) : rpm;
        if (!isfinite(value.rpm) || !isfinite(value.omega)) return false;
        s->rpm.value = value.rpm;
        s->rpm.valid = true;
        value.ready = true;
    }
    s->started = true;
    s->angle = mechanical;
    s->time_us = time_us;
    *out = value;
    return true;
}

/* 允许跨 uint32_t 回绕，要求各时刻在同一局部时间窗。 */
static float angle_at(float seconds, PeMotion m, float shift)
{
    return pe_angle_wrap(m.angle + m.omega*seconds - shift);
}

static bool PhaseAngle_Predict(const PeDriveParam *p, const PeTiming *t, PeMotion motion, PeAngles *out)
{
    const uint32_t bound = p->config.prediction_us;
    if ((t->sample_us[1] - t->sample_us[0] > p->config.skew_us) &&
        (t->sample_us[0] - t->sample_us[1] > p->config.skew_us)) return false;
    PeAngles angles;
    for (int j = 0; j < 2; ++j) {
        const float shift = j ? p->shift : 0;
        if (t->center_us[j] - t->load_us > bound) return false;
        const uint32_t ahead = t->sample_us[j] - t->position_us;
        const uint32_t center = t->center_us[j] - t->position_us;
        if ((ahead > bound && 0U - ahead > bound) ||
            (center > bound && 0U - center > bound)) return false;
        const float a = ahead <= bound ? (float)ahead : -(float)(0U - ahead);
        const float b = center <= bound ? (float)center : -(float)(0U - center);
        angles.sample[j] = angle_at(a*1e-6f, motion, shift);
        angles.center[j] = angle_at(b*1e-6f, motion, shift);
        if (!isfinite(angles.sample[j]) || !isfinite(angles.center[j])) return false;
    }
    *out = angles;
    return true;
}

bool PhaseAngle_Calc(const PeDriveParam *p, const PeTiming *t, PeMotion motion, PeAngles *out)
{
    return p && t && out && motion.ready && PhaseAngle_Predict(p, t, motion, out);
}

/* 速度、转矩共用已构建的对称步长。目标、增量和更新值是三个不同的量。 */
static PeScalar torque_step(float request, PeRange range, float step, float *state)
{
    const float target = request < range.low ? range.low : request > range.high ? range.high : request;
    if (step == 0) return (PeScalar){target, true, target != request};
    const float delta = target - *state;
    if (!isfinite(delta)) return (PeScalar){0};
    const float change = delta < -step ? -step : delta > step ? step : delta;
    const float updated = *state + change;
    if (!isfinite(updated)) return (PeScalar){0};
    *state = updated < range.low ? range.low : updated > range.high ? range.high : updated;
    return (PeScalar){*state, true, target != request || change != delta || updated != *state};
}

static bool speed_step(PeSpeed *s, const PeDriveParam *p, const PeDriveInput *in,
                       PeRange limits, float old_rpm)
{
    const PeDriveConfig *c = &p->config;
    float next = s->ramp;
    const PeScalar ramp = torque_step(in->command.target, (PeRange){-c->rpm_max, c->rpm_max},
                                      c->speed_rate*p->speed_period, &next);
    if (!ramp.valid) return false;
    if (limits.low == limits.high) {
        s->torque = 0;
        s->limited = true;
    } else {
        float raw;
        if (!PI_Axis_Calc(ramp.value - old_rpm, c->speed_kp, p->speed_ki_ts, limits.low,
                          limits.high, s->integral, &s->torque, &s->integral, &raw)) return false;
        s->limited = ramp.limited || s->torque != raw;
    }
    s->ramp = next;
    s->valid = true;
    s->event = in->event;
    s->time_us = in->now_us;
    return true;
}

bool SpdCtrl_Exec(PeSpeed *s, const PeDriveParam *p, const PeDriveInput *in,
                  PeRange limits, float old_rpm)
{
    return s && p && in && pe_in_range(0, limits) && isfinite(old_rpm) &&
           isfinite(in->command.target) && speed_step(s, p, in, limits, old_rpm);
}

bool TrqCmd_Exec(PeSpeed *s, const PeDriveParam *p, PeRange limits,
                 float request, float *torque)
{
    if (!s || !p || !torque || !pe_in_range(0, limits) || !isfinite(request)) return false;
    const PeScalar result = torque_step(request, limits, p->config.torque_rate*p->period,
                                        &s->torque_ramp);
    if (!result.valid) return false;
    *torque = result.value;
    return true;
}

static PeRange intersect_torque(const PeDriveParam *p, const PeDriveInput *in)
{
    const PeRange hard = p->config.search.torque, cmd = in->command.torque;
    return (PeRange){fmaxf(hard.low, cmd.low), fminf(hard.high, cmd.high)};
}

/* 调用方只在给定对象无效时进入。交集仅在活动组的 RUN 拍预先形成。 */
static bool current_command(const PeDriveParam *p, const PeDriveInput *in, PeMotion motion,
                            PeSpeed *s, PeCurrentCommand *out, const PeRange *prepared,
                            PeMotorPath path)
{
    const PeDriveCommand *cmd = &in->command;
    if (path == PE_PATH_UNIT) {
        if (!cmd->valid || !in->instance || !cmd->owner || in->version != p->version ||
            in->now_us - cmd->time_us >= p->config.command_us ||
            !motion.ready || (!prepared && !pe_in_range(0, cmd->torque))) return false;
    }
    if (path == PE_PATH_FRAME && !motion.ready) return false;
    const PeRange limits = prepared ? *prepared : intersect_torque(p, in);
    uint32_t origin = in->event;
    float torque = 0, request = 0;
    const PeDq *direct = NULL;
    if (cmd->source == PE_DIRECT) {
        if (path == PE_PATH_UNIT && !cmd->direct_authorized) return false;
        direct = &cmd->direct;
    } else {
        if (cmd->source == PE_SPEED) {
            if (path == PE_PATH_UNIT && (!s->valid ||
                in->now_us - s->time_us >= p->config.command_us)) return false;
            request = s->torque;
            origin = s->event;
        } else {
            if (path == PE_PATH_UNIT && cmd->source != PE_TORQUE) return false;
            request = cmd->target;
        }
        if (path == PE_PATH_UNIT && !isfinite(request)) return false;
        const PeScalar result = torque_step(request, limits, p->config.torque_rate*p->period,
                                            &s->torque_ramp);
        if (!result.valid) return false;
        torque = result.value;
    }
    /* 独立给定按历史顺序先推进斜坡，外来运动异常只阻止本次求解。 */
    if (path == PE_PATH_UNIT) {
        if (!isfinite(motion.omega) || !(fabsf(motion.angle) <= 128.0f*PE_TAU_F)) return false;
        for (int j = 0; j < 2; ++j)
            if (!(in->dc[j] > p->config.bridge[j].dc_min)) return false;
    }
    if (!pe_command_prepared(&p->machine, &p->config.search, limits, p->config.bridge, in->dc,
                             motion.omega, motion.angle, torque, direct, &out->point)) return false;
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
    static const PeCurrentCommand empty = {0};
    if (!out) return false;
    *out = empty;
    return p && in && s && in->bus_mask == 3 &&
           current_command(p, in, motion, s, out, NULL, PE_PATH_UNIT);
}

static bool Cur_Ctrl_Check(const PeCurrentState *s, const PeDriveParam *p, const PeDriveInput *in,
                           PeGate gate, PeDriveOutput *out)
{
    out->request.event = in->event;
    out->request.instance = in->instance;
    out->request.version = p->version;
    out->old = s->integral;
    if (out->faults) return false;
    if (gate == PE_GATE_BOOT) {
        if (p->config.bootstrap) out->request.gate = PE_GATE_BOOT;
        else out->faults |= PE_F_CONFIG;
        return false;
    }
    if (gate != PE_GATE_PWM) return false;
    if (!s->unresolved) return true;
    /* 未选择联合限幅积分律，不能把任一候选当成下一拍初值。 */
    out->unresolved = true;
    out->faults |= PE_F_CONTROL;
    return false;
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
    if (in->bus_mask != 3) out->faults |= PE_F_BUS;
    if (in->valid_mask != 63) out->faults |= PE_F_SENSOR;
    if (!Cur_Ctrl_Check(s, p, in, gate, out)) return false;
    /* 只有独立电流入口的给定可以来自外部。等待拍没有给定。 */
    const PeCurrentCommand *cmd = &out->command;
    if (!out->waiting && (!cmd->valid || cmd->instance != in->instance ||
        cmd->version != p->version || in->version != p->version || cmd->event != in->event ||
        !isfinite(cmd->point.current.x[0]) || !isfinite(cmd->point.current.x[1]) ||
        !isfinite(cmd->point.current.x[2]) || !isfinite(cmd->point.current.x[3]))) {
        out->faults |= PE_F_COMMAND;
        return false;
    }
    return true;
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

/* 仅处理已获准的 PWM。返回提交门极，正式状态由调用者统一写回。 */
static PeGate current_loop(const PeCurrentState *s, const PeDriveParam *p, const PeDriveInput *in,
                           PeDriveOutput *out, PeMotorPath path)
{
    PeAngles angle;
    if ((path == PE_PATH_CURRENT || (path != PE_PATH_ACTIVE && out->waiting)) &&
        !out->motion.ready) return PE_GATE_OFF;
    if (!PhaseAngle_Predict(p, &in->time, out->motion, &angle)) return PE_GATE_OFF;
    if (!Cur_Fbk_Calc(&in->phase, angle.sample, &out->feedback)) {
        out->faults |= PE_F_SENSOR;
    } else if (s->previous && !out->waiting) {
        PePhases voltage;
        out->loop_called = true;
        /* 自产给定已使用同一机器、速度和两桥。外部给定没有这层保证。 */
        if (path == PE_PATH_CURRENT) {
            for (int j = 0; j < 2; ++j) {
                const PeBridge *b = &p->config.bridge[j];
                if (!(in->dc[j] > b->dc_min) || !isfinite(in->dc[j]) ||
                    in->dc[j]*(b->duty.high - b->duty.low) == 0) {
                    out->faults |= PE_F_CONTROL;
                    return PE_GATE_PWM;
                }
            }
        }
        if (!pe_current_prepared(&p->machine, &p->gains, &out->command.point.current,
                                 &out->feedback, out->motion.omega, &s->integral, &out->control) ||
            !Cur_Phase_Calc(&out->control.voltage, angle.center, &voltage) ||
            !pe_modulate_prepared(&voltage, p->config.bridge, in->dc, &out->modulation))
            out->faults |= PE_F_CONTROL;
    }
    return PE_GATE_PWM;
}

void CurCtrl_Exec(PeCurrentState *s, const PeDriveParam *p, const PeDriveInput *in,
                  PeGate gate, PeDriveOutput *out)
{
    if (CurCtrl_Begin(s, p, in, gate, out))
        gate = current_loop(s, p, in, out, PE_PATH_CURRENT);
    CurCtrl_Commit(s, in, gate, out);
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
                if (!prepared || !speed_step(&s->speed, p, in, *prepared, old_rpm))
                    out->faults |= PE_F_COMMAND;
            } else if (!s->published && !s->speed.valid) out->waiting = true;
        }
    }
    return gate;
}

PeGate MtrCtrl_Speed(PeDrive *s, const PeDriveParam *p, const PeDriveInput *in,
                     bool speed_due, float old_rpm, PeDriveOutput *out)
{
    if (s->mode == PE_RUN && !out->faults && s->source == PE_SPEED && speed_due) {
        const PeRange limits = intersect_torque(p, in);
        return speed_gate(s, p, in, speed_due, old_rpm, out, &limits);
    }
    return speed_gate(s, p, in, speed_due, old_rpm, out, NULL);
}

static void publish_command(PeDrive *s, const PeDriveParam *p, const PeDriveInput *in,
                            PeGate gate, PeDriveOutput *out, const PeRange *prepared,
                            PeMotorPath path)
{
    if (gate != PE_GATE_PWM || out->faults || out->waiting) return;
    if (path == PE_PATH_UNIT) {
        static const PeCurrentCommand empty = {0};
        out->command = empty;
    } else if (in->command.source == PE_SPEED && !out->speed_called) {
        /* 未发布时，越过 speed_gate 的等待分支已保证存在首个保持值。 */
        if ((s->published && !s->speed.valid) ||
            in->now_us - s->speed.time_us >= p->config.command_us) {
            out->faults |= PE_F_COMMAND;
            return;
        }
    }
    if (!current_command(p, in, out->motion, &s->speed, &out->command, prepared, path))
        out->faults |= PE_F_COMMAND;
    else {
        s->published = true;
        out->limited = s->speed.limited || out->command.point.derated ||
                       out->command.point.injection_removed;
    }
}

void MtrCtrl_Command(PeDrive *s, const PeDriveParam *p, const PeDriveInput *in,
                     PeGate gate, PeDriveOutput *out)
{
    if (in->bus_mask == 3) publish_command(s, p, in, gate, out, NULL, PE_PATH_UNIT);
    else if (gate == PE_GATE_PWM && !out->faults && !out->waiting) {
        static const PeCurrentCommand empty = {0};
        out->command = empty;
        out->faults |= PE_F_COMMAND;
    }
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
    MtrCtrl_Run(s, p, in, speed_due, old_rpm, out, PE_PATH_UNIT);
}

void MtrCtrl_Run(PeDrive *s, const PeDriveParam *p, const PeDriveInput *in,
                 bool speed_due, float old_rpm, PeDriveOutput *out, PeMotorPath path)
{
    /* 整拍已接收命令。独立速度拍共用一次交集，其他独立给定由首次消费者处理。 */
    PeRange limits;
    const PeRange *shared = NULL;
    if (s->mode == PE_RUN && !out->faults &&
        (path != PE_PATH_UNIT || (s->source == PE_SPEED && speed_due &&
         isfinite(in->command.target) && isfinite(old_rpm) && pe_in_range(0, in->command.torque)))) {
        limits = intersect_torque(p, in);
        shared = &limits;
    }
    const PeGate gate = speed_gate(s, p, in, speed_due, old_rpm, out, shared);
    if (path == PE_PATH_ACTIVE || in->bus_mask == 3) {
        publish_command(s, p, in, gate, out, shared, path);
    } else {
        /* 原掩码只读一次。保留本来要发布给定时的并发指令故障。 */
        if (gate == PE_GATE_PWM && !out->faults && !out->waiting) {
            if (path == PE_PATH_UNIT) {
                static const PeCurrentCommand empty = {0};
                out->command = empty;
            }
            out->faults |= PE_F_COMMAND;
        }
        out->faults |= PE_F_BUS;
    }
    if (path == PE_PATH_UNIT) {
        static const PeActuation idle = {0};
        out->request = idle;
        out->loop_called = out->unresolved = false;
        if (in->trip_mask) out->faults |= PE_F_TRIP;
    }
    /* 外来原值可能含高位，不能用诊断合成后的六位代替。 */
    if (path != PE_PATH_ACTIVE && in->valid_mask != 63) out->faults |= PE_F_SENSOR;
    PeGate commit = gate;
    if (Cur_Ctrl_Check(&s->current, p, in, gate, out))
        commit = current_loop(&s->current, p, in, out, path);
    CurCtrl_Commit(&s->current, in, commit, out);
    MtrCtrl_Finish(s, gate, out);
}
