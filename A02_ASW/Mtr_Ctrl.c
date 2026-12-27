/* SPDX-License-Identifier: Apache-2.0 */
#include "Drive_Ctrl_Internal.h"
#include "DTP_Ctrl_Internal.h"
#include "PI_Reg_Internal.h"
#include <math.h>
#include <stddef.h>

#if PE_INTEGRATION_TEST
PeCurrentTrace IT_current;
#endif

/* 只供未产出或失败的阶段使用，避免在快环栈上构造整组零值。 */
static const PeCurrentCommand empty_command = {0};
static const PeAxes empty_feedback = {{0}};
static const PeRegulation empty_control = {0};
static const PeModulation empty_modulation = {0};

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

/* 在扣除绕组相移前保留未回绕的预测值。 */
static inline float angle_at(float seconds, PeMotion m)
{
    return m.angle + m.omega*seconds;
}

static bool PhaseAngle_Predict(const PeDriveParam *p, const PeTiming *t, PeMotion motion,
                               bool local, PeAngles *out)
{
    const uint32_t bound = p->config.prediction_us;
    /* 本地时序由 acquire 构造，准入已确认周期在外推窗内。 */
    if (local) {
        if (t->center_us[0] - t->position_us > bound) return false;
        const float sample = angle_at(p->sample_s, motion);
        const float center = angle_at(p->center_s, motion);
        out->sample[0] = pe_angle_wrap(sample);
        out->center[0] = pe_angle_wrap(center);
        /* 本地作用中心至多外推 1.5 周期，采样时差仍需单独核对。 */
        return isfinite(out->sample[0]) && sample - p->shift >= -128.0f*PE_TAU_F;
    }
    /* 外来时刻允许跨 uint32_t 回绕，要求各时刻在同一局部时间窗。 */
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
        angles.sample[j] = pe_angle_wrap(angle_at(a*1e-6f, motion) - shift);
        angles.center[j] = pe_angle_wrap(angle_at(b*1e-6f, motion) - shift);
        if (!isfinite(angles.sample[j]) || !isfinite(angles.center[j])) return false;
    }
    *out = angles;
    return true;
}

bool PhaseAngle_Calc(const PeDriveParam *p, const PeTiming *t, PeMotion motion, PeAngles *out)
{
    return p && t && out && motion.ready && PhaseAngle_Predict(p, t, motion, false, out);
}

/* 速度、转矩共用已构建的对称步长。目标、增量和更新值是三个不同的量。 */
static inline PeScalar torque_step(float request, PeRange range, float step, float *state)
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
                                      p->speed_step, &next);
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
    const PeScalar result = torque_step(request, limits, p->torque_step, &s->torque_ramp);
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
        const PeScalar result = torque_step(request, limits, p->torque_step, &s->torque_ramp);
        if (!result.valid) return false;
        torque = result.value;
    }
    /* 独立给定按历史顺序先推进斜坡，外来运动异常只阻止本次求解。 */
    if (path == PE_PATH_UNIT) {
        if (!isfinite(motion.omega) || !(fabsf(motion.angle) <= 128.0f*PE_TAU_F)) return false;
    }
    if (!pe_command_prepared(&p->machine, &p->config.search, limits, p->config.bridge,
                             path == PE_PATH_UNIT ? NULL : &p->base, in->Dc_Bus_Volt_Meas,
                             motion.omega, motion.angle, torque, direct,
                             &out->point)) return false;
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
    if (!out) return false;
    *out = empty_command;
    return p && in && s && in->bus_mask == 3 &&
           current_command(p, in, motion, s, out, NULL, PE_PATH_UNIT);
}

static const PeMotorCtrlState stopped = {0};

void MtrCtrl_Reset(PeMotorCtrlState *s)
{
    *s = stopped;
}

void CurCtrl_Commit(PeCurrentState *s, const PeDriveInput *in, PeGate gate, PeDriveOutput *out)
{
    if (out->faults || gate != PE_GATE_PWM) {
        *s = stopped.current;
        return;
    }
    s->previous = true;
    if (out->loop_called) {
        PeActuation *request = &out->request;
        request->gate = PE_GATE_PWM;
        request->load_id = in->time.load_id;
        request->clock = in->time.clock;
        request->duty = out->modulation.duty;
        request->permit = request->valid = true;
        out->limited |= out->control.limited != 0;
        /* 任一桥跨度饱和时只保持四轴积分，下一拍仍按有效前拍调节。 */
        if (out->modulation.limiting) out->limited = true;
        else s->integral = out->control.next;
    } else {
        s->integral = stopped.current.integral;
    }
}

/* 仅处理已获准的 PWM。返回提交门极，正式状态由调用者统一写回。 */
static PeGate current_loop(const PeCurrentState *s, const PeDriveParam *p, const PeDriveInput *in,
                           PeDriveOutput *out, PeMotorPath path)
{
    PeAngles angle;
    if (path != PE_PATH_ACTIVE && out->waiting && !out->motion.ready) return PE_GATE_OFF;
    if (!PhaseAngle_Predict(p, &in->time, out->motion, path == PE_PATH_ACTIVE, &angle))
        return PE_GATE_OFF;
    /* 采样与作用中心各判一次；独立电机入口仍逐组使用传入的预测角。 */
    const PeTiming *t = &in->time;
    const bool same_sample = path == PE_PATH_ACTIVE ||
        (path == PE_PATH_FRAME && t->sample_us[0] == t->sample_us[1]);
#if PE_INTEGRATION_TEST
    IT_current.sample = angle.sample[0];
    IT_current.center = angle.center[0];
    IT_current.same_sample = same_sample;
    IT_current.sampled = true;
#endif
    if (!Cur_Fbk_Calc(&in->phase, angle.sample, same_sample, &out->feedback)) {
        out->faults |= PE_F_SENSOR;
    } else if (s->previous && !out->waiting) {
        /* 整拍独占输出直到返回。独立入口只在该级成功后覆盖调用者的结果。 */
        const bool unit = path == PE_PATH_UNIT;
        const PeAxes *ref = &out->command.point.current;
        const float omega = out->motion.omega, minimum = p->config.mod.Dc_Bus_Volt_Min;
        PePhases voltage;
        out->loop_called = true;
        const bool ok = unit ?
            pe_current_staged(&p->machine, &p->gains, ref, &out->feedback, omega, &s->integral, &out->control) :
            pe_current_prepared(&p->machine, &p->gains, ref, &out->feedback, omega, &s->integral, &out->control);
        if (ok) {
            const bool same_center = path == PE_PATH_ACTIVE ||
                (path == PE_PATH_FRAME && t->center_us[0] == t->center_us[1]);
            if (Cur_Phase_Calc(&out->control.voltage, angle.center, same_center, &voltage)) {
#if PE_INTEGRATION_TEST
                IT_current.voltage = voltage;
                IT_current.same_center = same_center;
                IT_current.transformed = true;
#endif
                const bool modulated = unit ?
                    pe_modulate_staged(&voltage, p->config.bridge, in->Dc_Bus_Volt_Meas,
                                        minimum, &out->modulation) :
                    pe_modulate_prepared(&voltage, p->config.bridge, p->base.duty,
                                         in->Dc_Bus_Volt_Meas, minimum, &out->modulation);
                if (modulated) return PE_GATE_PWM;
            }
        } else if (!unit) out->control = empty_control;
        if (!unit) out->modulation = empty_modulation;
        out->faults |= PE_F_CONTROL;
    }
    return PE_GATE_PWM;
}

static bool publish_command(PeDrive *s, const PeDriveParam *p, const PeDriveInput *in,
                            PeGate gate, PeDriveOutput *out, const PeRange *prepared,
                            PeMotorPath path)
{
    /* 返回母线是否可用。整拍入口另外登记母线故障。 */
    if (path != PE_PATH_ACTIVE && in->bus_mask != 3) {
        if (gate == PE_GATE_PWM && !out->faults && !out->waiting) {
            if (path == PE_PATH_UNIT) out->command = empty_command;
            out->faults |= PE_F_COMMAND;
        }
        return false;
    }
    if (gate != PE_GATE_PWM || out->faults || out->waiting) return true;
    if (path == PE_PATH_UNIT) out->command = empty_command;
    else if (in->command.source == PE_SPEED && !out->speed_called) {
        /* 首发未到期时已等待。保持拍只需判断历史时效。 */
        if (in->now_us - s->control.speed.time_us >= p->config.command_us) {
            out->faults |= PE_F_COMMAND;
            return true;
        }
    }
    if (!current_command(p, in, out->motion, &s->control.speed, &out->command, prepared, path))
        out->faults |= PE_F_COMMAND;
    else {
        s->control.published = true;
        out->limited = s->control.speed.limited || out->command.point.derated ||
                       out->command.point.injection_removed;
    }
    return true;
}

void MtrCtrl_Command(PeDrive *s, const PeDriveParam *p, const PeDriveInput *in,
                     PeGate gate, PeDriveOutput *out)
{
    (void)publish_command(s, p, in, gate, out, NULL, PE_PATH_UNIT);
}

void MtrCtrl_Finish(PeDrive *s, PeGate gate, PeDriveOutput *out)
{
    out->request.bootstrap_id = s->boot.id;
    if (gate != PE_GATE_PWM || out->faults) {
        s->control.speed = stopped.speed;
        s->control.published = false;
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
#if PE_INTEGRATION_TEST
    IT_current = (PeCurrentTrace){.instance = in->instance, .event = in->event};
#endif
    /* 整拍已接收命令。独立速度拍共用一次交集，其他独立给定由首次消费者处理。 */
    PeRange limits;
    const PeRange *shared = NULL;
    if (path == PE_PATH_ACTIVE) {
        /* acquire 同源限矩，允许的在线切版只修改速度斜率。 */
        shared = &p->config.search.torque;
    } else if (s->mode == PE_RUN && !out->faults &&
        (path != PE_PATH_UNIT || (s->source == PE_SPEED && speed_due &&
         isfinite(in->command.target) && isfinite(old_rpm) && pe_in_range(0, in->command.torque)))) {
        limits = intersect_torque(p, in);
        shared = &limits;
    }
    PeGate gate = PE_GATE_OFF;
    if (path != PE_PATH_ACTIVE || s->mode != PE_STANDBY) {
        if (s->mode == PE_BOOTSTRAP && !s->boot.exiting) gate = PE_GATE_BOOT;
        if (s->mode == PE_RUN && !out->faults) {
            gate = PE_GATE_PWM;
            if (s->source == PE_SPEED) {
                if (speed_due) {
                    out->speed_called = true;
                    out->speed_feedback = old_rpm;
                    /* 整拍首发与 PI 共用拍初反馈。独立入口沿用调用者提供的初值。 */
                    if (!s->control.published && path != PE_PATH_UNIT) s->control.speed.ramp = old_rpm;
                    if (!shared || !speed_step(&s->control.speed, p, in, *shared, old_rpm))
                        out->faults |= PE_F_COMMAND;
                } else if (!s->control.published && !s->control.speed.valid) out->waiting = true;
            }
        }
        if (!publish_command(s, p, in, gate, out, shared, path)) out->faults |= PE_F_BUS;
    }
    if (path == PE_PATH_UNIT) {
        static const PeActuation idle = {0};
        out->request = idle;
        out->loop_called = false;
        if (in->trip_mask) out->faults |= PE_F_TRIP;
    }
    /* 外来原值可能含高位，不能用诊断合成后的六位代替。 */
    if (path != PE_PATH_ACTIVE && in->valid_mask != 63) out->faults |= PE_F_SENSOR;
    out->request.event = in->event;
    out->request.instance = in->instance;
    out->request.version = p->version;
    out->old = s->control.current.integral;
    PeGate commit = gate;
    if (!out->faults) {
        if (gate == PE_GATE_PWM) commit = current_loop(&s->control.current, p, in, out, path);
        else if (gate == PE_GATE_BOOT) {
            if (p->config.bootstrap) out->request.gate = PE_GATE_BOOT;
            else out->faults |= PE_F_CONFIG;
        }
    }
    if (path == PE_PATH_ACTIVE && !out->loop_called) {
        /* 等待、首资格和中途退出都可能保留本拍已完成的给定或反馈。 */
        if (!out->command.valid) out->command = empty_command;
        if (commit != PE_GATE_PWM || out->faults) out->feedback = empty_feedback;
        out->control = empty_control;
        out->modulation = empty_modulation;
    }
    /* 预测失效只清电流资格。整拍退出由状态转换统一复位。 */
    out->request.bootstrap_id = s->boot.id;
    if (gate == PE_GATE_PWM && !out->faults) {
        CurCtrl_Commit(&s->control.current, in, commit, out);
    } else {
        out->command.valid = false;
        if (path == PE_PATH_UNIT) MtrCtrl_Reset(&s->control);
    }
}
