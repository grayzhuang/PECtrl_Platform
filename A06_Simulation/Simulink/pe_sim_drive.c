/* SPDX-License-Identifier: Apache-2.0 */
#include "pe_sim_drive.h"
#include "pe_replay.h"
#include <math.h>
#include <string.h>

/* C Caller 的字节端口不要求结构体对齐。只在本次仿真中复制无指针对象，
 * 不持有全局实例或工作区地址。模型的 Unit Delay 是跨拍状态的唯一写者。 */
typedef struct {
    PeDriveRte rte;
    uint32_t event;
} SimState;

typedef struct {
    SimState state;
    PeDriveInput in;
    PeDriveOutput out;
    PeStatus status;
    PeGate gate;
    float old_rpm;
    bool sense;
} SimTick;

typedef char StateFits[(sizeof(SimState) <= PE_SIM_STATE) ? 1 : -1];
typedef char TickFits[(sizeof(SimTick) <= PE_SIM_TICK) ? 1 : -1];

static SimTick unpack(const uint8_t *src)
{
    SimTick t;
    memcpy(&t, src, sizeof t);
    return t;
}

static void pack(uint8_t *dest, const SimTick *t)
{
    memcpy(dest, t, sizeof *t);
    memset(dest + sizeof *t, 0, PE_SIM_TICK - sizeof *t);
}

void pe_sim_sample(const double samples[11], double motor, const uint8_t state[PE_SIM_STATE],
                   uint8_t tick[PE_SIM_TICK])
{
    SimTick t = {0};
    memcpy(&t.state, state, sizeof t.state);
    PeDriveRte *r = &t.state.rte;
    if (!r->initialized) {
        PeDriveConfig config = ProductConfig_Default();
        config.motor = motor == 1 ? MTR_DTPPMSM_01 : motor == 2 ? MTR_DTPPMSM_02 : MTR_NONE;
        t.status = pe_drive_init(r, &config, 1, 0, 1);
    }
    if (t.status == PE_OK && !pe_replay_input(r, t.state.event, samples, &t.in))
        t.status = PE_INVALID;
    pack(tick, &t);
}

void pe_sim_schedule(const uint8_t src[PE_SIM_TICK], uint8_t tick[PE_SIM_TICK], uint16_t *due)
{
    SimTick t = unpack(src);
    if (t.status == PE_OK) {
        const PeDriveInput frame = t.in;
        const PeWindowState window = pe_pc_window(&frame);
        t.status = pe_rte_begin(&t.state.rte, &frame, &window, &t.out, &t.in);
    }
    *due = t.status == PE_OK && t.state.rte.speed_due;
    pack(tick, &t);
}

void pe_sim_check(const uint8_t src[PE_SIM_TICK], uint8_t tick[PE_SIM_TICK], uint16_t *healthy)
{
    SimTick t = unpack(src);
    PeDriveRte *r = &t.state.rte;
    t.old_rpm = r->drive.motion.rpm.value;
    *healthy = t.status == PE_OK && CtrlSw_Check(&r->drive, &r->active, &t.in, &t.out);
    pack(tick, &t);
}

void pe_sim_state(const uint8_t src[PE_SIM_TICK], uint16_t healthy, uint8_t tick[PE_SIM_TICK])
{
    SimTick t = unpack(src);
    PeDriveRte *r = &t.state.rte;
    if (t.status == PE_OK) CtrlSw_State(&r->drive, &r->active, &t.in, healthy != 0, &t.out);
    pack(tick, &t);
}

void pe_sim_speed(const uint8_t src[PE_SIM_TICK], uint16_t due, uint8_t tick[PE_SIM_TICK])
{
    SimTick t = unpack(src);
    PeDriveRte *r = &t.state.rte;
    if (t.status == PE_OK)
        t.gate = MtrCtrl_Speed(&r->drive, &r->active, &t.in, due != 0, t.old_rpm, &t.out);
    pack(tick, &t);
}

void pe_sim_command(const uint8_t src[PE_SIM_TICK], uint8_t tick[PE_SIM_TICK], float ref[4])
{
    SimTick t = unpack(src);
    PeDriveRte *r = &t.state.rte;
    if (t.status == PE_OK) MtrCtrl_Command(&r->drive, &r->active, &t.in, t.gate, &t.out);
    memcpy(ref, t.out.command.point.current.x, sizeof t.out.command.point.current.x);
    pack(tick, &t);
}

void pe_sim_guard(const uint8_t src[PE_SIM_TICK], uint8_t tick[PE_SIM_TICK], float phase[6])
{
    SimTick t = unpack(src);
    PeDriveRte *r = &t.state.rte;
    t.sense = t.status == PE_OK &&
        CurCtrl_Begin(&r->drive.current, &r->active, &t.in, t.gate, &t.out);
    memcpy(phase, t.in.phase.x, sizeof t.in.phase.x);
    pack(tick, &t);
}

void pe_sim_angles(const uint8_t src[PE_SIM_TICK], uint8_t tick[PE_SIM_TICK],
                   float sample[2], float center[2])
{
    SimTick t = unpack(src);
    PeAngles a = {0};
    if (t.sense && !PhaseAngle_Calc(&t.state.rte.active, &t.in.time, t.out.motion, &a))
        t.out.faults |= PE_F_DEADLINE;
    memcpy(sample, a.sample, sizeof a.sample);
    memcpy(center, a.center, sizeof a.center);
    pack(tick, &t);
}

void pe_sim_forward(const uint8_t src[PE_SIM_TICK], const float phase[6], const float sample[2],
                    uint8_t tick[PE_SIM_TICK], float feedback[4], uint16_t *run)
{
    SimTick t = unpack(src);
    PePhases current;
    memcpy(current.x, phase, sizeof current.x);
    if (t.sense && !t.out.faults && !pe_phase_to_axes(&current, sample, &t.out.feedback))
        t.out.faults |= PE_F_SENSOR;
    *run = t.sense && !t.out.faults && t.state.rte.drive.current.previous && !t.out.waiting;
    t.out.loop_called = *run != 0;
    memcpy(feedback, t.out.feedback.x, sizeof t.out.feedback.x);
    pack(tick, &t);
}

/* 以下三个端口函数仅在电流调节使能子系统内执行。四个 pe_pi_step 块之间无共享状态。 */
void pe_sim_decouple(const uint8_t src[PE_SIM_TICK], const float feedback[4],
                     uint8_t tick[PE_SIM_TICK], float feedforward[4], float gains[20])
{
    SimTick t = unpack(src);
    const PeDriveParam *p = &t.state.rte.active;
    const PeCurrentGains *g = &p->gains;
    PeAxes axes;
    memcpy(axes.x, feedback, sizeof axes.x);
    PeAxes *ff = &t.out.control.feedforward;
    if (!pe_machine_valid(&p->machine) || !isfinite(t.out.motion.omega) ||
        (g->decouple && !pe_decouple(&p->machine, axes, t.out.motion.omega, ff)))
        t.out.faults |= PE_F_CONTROL;
    memcpy(feedforward, ff->x, sizeof ff->x);
    for (int i = 0; i < PE_AXES; ++i) {
        if (!pe_in_range(0, g->voltage[i])) t.out.faults |= PE_F_CONTROL;
        gains[5*i] = g->kp.x[i];
        gains[5*i+1] = g->ki_ts.x[i];
        gains[5*i+2] = g->voltage[i].low;
        gains[5*i+3] = g->voltage[i].high;
        gains[5*i+4] = t.out.old.x[i];
    }
    pack(tick, &t);
}

void pe_sim_inverse(const uint8_t src[PE_SIM_TICK], const float center[2], const float voltage[4],
                    const float candidate[4], const uint16_t valid[4],
                    uint8_t tick[PE_SIM_TICK], float phaseV[6])
{
    SimTick t = unpack(src);
    PeRegulation *reg = &t.out.control;
    const PeCurrentGains *g = &t.state.rte.active.gains;
    PePhases phases = {0};
    for (int i = 0; i < PE_AXES; ++i) {
        if (!valid[i] || !isfinite(voltage[i]) || !isfinite(candidate[i]))
            t.out.faults |= PE_F_CONTROL;
        reg->voltage.x[i] = voltage[i];
        reg->next.x[i] = candidate[i];
        /* 与 pe_current_step 一致，仅重建未限幅值用于诊断。 */
        const float e = t.out.command.point.current.x[i] - t.out.feedback.x[i];
        reg->raw.x[i] = g->kp.x[i]*e + t.out.old.x[i];
        if (!pe_in_range(reg->raw.x[i], g->voltage[i])) reg->limited |= (uint16_t)(1U << i);
    }
    if (!t.out.faults && !pe_axes_to_phase(&reg->voltage, center, &phases))
        t.out.faults |= PE_F_CONTROL;
    memcpy(phaseV, phases.x, sizeof phases.x);
    pack(tick, &t);
}

void pe_sim_modulate(const uint8_t src[PE_SIM_TICK], const float phaseV[6],
                     uint8_t tick[PE_SIM_TICK], float duty[6])
{
    SimTick t = unpack(src);
    PePhases phases;
    memcpy(phases.x, phaseV, sizeof phases.x);
    PeBridge bridge[2];
    for (int j = 0; j < 2; ++j) {
        bridge[j] = t.state.rte.active.config.bridge[j];
        bridge[j].dc = t.in.dc[j];
    }
    if (!t.out.faults && !pe_modulate(&phases, bridge, &t.out.modulation))
        t.out.faults |= PE_F_CONTROL;
    memcpy(duty, t.out.modulation.duty.x, sizeof t.out.modulation.duty.x);
    pack(tick, &t);
}

void pe_sim_commit(const uint8_t src[PE_SIM_TICK], const float duty[6], uint8_t tick[PE_SIM_TICK])
{
    SimTick t = unpack(src);
    if (t.status == PE_OK) {
        if (t.out.loop_called)
            memcpy(t.out.modulation.duty.x, duty, sizeof t.out.modulation.duty.x);
        CurCtrl_Commit(&t.state.rte.drive.current, &t.in, t.gate, &t.out);
    }
    pack(tick, &t);
}

void pe_sim_finish(const uint8_t src[PE_SIM_TICK], uint8_t tick[PE_SIM_TICK])
{
    SimTick t = unpack(src);
    if (t.status == PE_OK) MtrCtrl_Finish(&t.state.rte.drive, t.gate, &t.out);
    pack(tick, &t);
}

void pe_sim_latch(const uint8_t src[PE_SIM_TICK], uint8_t tick[PE_SIM_TICK])
{
    SimTick t = unpack(src);
    if (t.status == PE_OK) CtrlSw_Latch(&t.state.rte.drive, &t.in, &t.out);
    pack(tick, &t);
}

void pe_sim_submit(const uint8_t src[PE_SIM_TICK], uint8_t tick[PE_SIM_TICK])
{
    SimTick t = unpack(src);
    if (t.status == PE_OK) {
        const PeWindowState window = pe_pc_window(&t.in);
        t.status = pe_rte_finish(&t.state.rte, &t.in, &window, &t.out, PE_OK);
    }
    pack(tick, &t);
}

void pe_sim_publish(const uint8_t src[PE_SIM_TICK], double control[19],
                    uint8_t next[PE_SIM_STATE], uint16_t *ok)
{
    SimTick t = unpack(src);
    *ok = t.status == PE_OK || t.status == PE_WAIT || t.status == PE_REJECTED;
    pe_replay_output(&t.state.rte, &t.out, control);
    ++t.state.event;
    memcpy(next, &t.state, sizeof t.state);
    memset(next + sizeof t.state, 0, PE_SIM_STATE - sizeof t.state);
}
