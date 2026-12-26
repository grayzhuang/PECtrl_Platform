/* SPDX-License-Identifier: Apache-2.0 */
#include "pe_drive_pc.h"
#include "pe_test.h"
#include <float.h>

static PeDriveInput frame(const PeDriveRte *r, uint32_t k)
{
    PeDriveInput in = pe_pc_frame(r,k,k*100U);
    in.command.enable = k >= 3;
    return in;
}

static PeStatus step(PeDriveRte *r, PeDriveInput in, PeDriveOutput *o)
{
    const PeWindowState w = pe_pc_window(&in);
    return pe_rte_fast_step(r,&in,&w,o);
}

static int startup(PeDriveRte *r, PeDriveOutput *o, uint32_t instance)
{
    const PeDriveConfig c = ProductConfig_Default();
    CHECK(pe_drive_init(r,&c,instance,0,1)==PE_OK);
    for (uint32_t k=0; k<4; ++k) {
        CHECK(step(r,frame(r,k),o)==PE_OK && !o->faults && !o->loop_called);
        CHECK(!o->request.valid && o->request.gate==PE_GATE_OFF);
    }
    CHECK(o->mode==PE_RUN && r->drive.current.previous);
    return 0;
}

static int trace(void)
{
    PeDriveRte r;
    PeDriveOutput o;
    CHECK(!startup(&r,&o,1));
    CHECK(step(&r,frame(&r,4),&o)==PE_OK && o.loop_called && !o.speed_called && !r.pwm.inhibited);
    CHECK(NEAR(o.command.point.current.x[1],2) && NEAR(o.control.voltage.x[1],2));
    CHECK(NEAR(r.drive.current.integral.x[1],0.2));
    const double duty[] = {0.5,0.5+sqrt(3.0)/10,0.5-sqrt(3.0)/10,0.65,0.65,0.35};
    for (int i=0; i<6; ++i) CHECK(NEAR(o.request.duty.x[i],duty[i]));
    PeDriveRte copy = r;
    CHECK(step(&r,frame(&r,4),&o)==PE_DUPLICATE && r.calls==5 && !r.pwm.inhibited);
    CHECK(!memcmp(r.pwm.compare,copy.pwm.compare,sizeof r.pwm.compare));
    CHECK(NEAR(r.drive.current.integral.x[1],0.2));
    CHECK(step(&r,frame(&r,5),&o)==PE_OK && NEAR(o.control.voltage.x[1],2.2));
    CHECK(NEAR(r.drive.current.integral.x[1],0.4));
    PeDriveInput in = frame(&copy,5);
    in.valid_mask = 31;
    CHECK(step(&copy,in,&o)==PE_OK && o.faults==PE_F_SENSOR && !o.loop_called);
    CHECK(!o.request.valid && copy.drive.current.integral.x[1]==0 && copy.pwm.inhibited);
    CHECK(NEAR(r.drive.current.integral.x[1],0.4));
    in = frame(&r,6);
    in.command.target = 0;
    r.drive.current.integral = (PeAxes){{0}};
    CHECK(step(&r,in,&o)==PE_OK && o.request.valid && o.request.duty.x[5]==0.5f);
    in = frame(&r,7); in.command.source = PE_DIRECT; in.command.direct_authorized = true;
    CHECK(step(&r,in,&o)==PE_OK && !o.request.valid && !r.drive.current.previous);
    return 0;
}

static int timing(void)
{
    PeDriveRte r;
    PeDriveOutput o;
    PeDriveConfig c = ProductConfig_Default();
    CHECK(pe_drive_init(&r,&c,1,0,1)==PE_OK);
    PeDriveInput in = frame(&r,0);
    PeDriveRte first = r;
    PeWindowState mismatch = pe_pc_window(&in);
    ++mismatch.load_id;
    CHECK(pe_rte_fast_step(&first,&in,&mismatch,&o)==PE_REJECTED && !o.faults);
    CHECK(!first.acquired && !first.seen_event && !first.calls && first.pwm.inhibited);
    CHECK(step(&first,in,&o)==PE_OK && first.acquired && first.calls==1 && !o.faults);
    in.present = false;
    CHECK(step(&r,in,&o)==PE_WAIT && !r.calls);
    in = pe_pc_frame(&r,1,c.timeout_us);
    CHECK(step(&r,in,&o)==PE_REJECTED && o.faults==PE_F_FRAME && !r.calls);
    in = pe_pc_frame(&r,2,c.timeout_us+100);
    CHECK(step(&r,in,&o)==PE_REJECTED && !r.calls);
    in = pe_pc_frame(&r,3,c.timeout_us+200);
    in.command.reset = in.reset_authorized = true;
    CHECK(step(&r,in,&o)==PE_WAIT && !r.calls && !r.drive.latched);
    CHECK(step(&r,pe_pc_frame(&r,4,c.timeout_us+300),&o)==PE_OK && o.mode==PE_INIT);
    CHECK(!startup(&r,&o,1));
    PeDriveRte copy = r;
    in = frame(&r,4); in.sample = 3;
    CHECK(step(&r,in,&o)==PE_OK && (o.faults&PE_F_FRAME) && !o.request.valid);
    in = frame(&copy,4); in.time.load_id++;
    PeWindowState w = pe_pc_window(&in); w.load_id--;
    CHECK(pe_rte_fast_step(&copy,&in,&w,&o)==PE_REJECTED && !o.faults);
    CHECK(copy.pwm.inhibited && copy.calls==4 && !copy.drive.latched);
    in = frame(&copy,4);
    w = pe_pc_window(&in);
    ++w.clock;
    CHECK(pe_rte_fast_step(&copy,&in,&w,&o)==PE_REJECTED && !o.faults && copy.calls==4);
    /* 作用中心超出外推域时，不能用无效角度继续调制。 */
    in.time.center_us[1] = in.now_us + copy.active.config.prediction_us + 1;
    CHECK(step(&copy,in,&o)==PE_OK && !o.faults && !o.request.valid && copy.pwm.inhibited);
    PeMotion m = {0,0,100,true};
    PeTiming t = {50,{50,60},200,{250,260},1,1};
    PeAngles a;
    CHECK(PhaseAngle_Calc(&r.active,&t,m,&a));
    CHECK(NEAR(a.sample[0],0) && NEAR(a.sample[1],PE_TAU_F+0.001-PE_PI_F/6));
    CHECK(NEAR(a.center[0],0.020) && NEAR(a.center[1],PE_TAU_F+0.021-PE_PI_F/6));
    r.active.config.prediction_us = 205;
    CHECK(!PhaseAngle_Calc(&r.active,&t,m,&a));
    c.period_us = 1000; c.speed_div = 1; c.speed_phase = 0;
    CHECK(AswParam_Build(&c,1,&r.active));
    PeMotionState s = {0};
    CHECK(MotionFbk_Upd(&s,&r.active,359*PE_PI_F/180,0,&m) && !m.ready);
    CHECK(MotionFbk_Upd(&s,&r.active,PE_PI_F/180,1000,&m) && fabs(m.rpm-333.333)<0.01);
    CHECK(!MotionFbk_Upd(&s,&r.active,PE_PI_F/180,1000,&m));
    CHECK(!MotionFbk_Upd(&s,&r.active,PE_PI_F+PE_PI_F/180,2000,&m));
    return 0;
}

static int admission(void)
{
    PeDriveRte r;
    PeDriveOutput o;
    CHECK(!startup(&r,&o,1));
    for (uint16_t mask=0; mask<64; ++mask) {
        PeDriveRte a = r;
        PeDriveInput in = frame(&a,4);
        in.valid_mask = mask;
        CHECK(step(&a,in,&o)==PE_OK && o.request.valid==(mask==63));
        CHECK(a.drive.bad_phase==(63U^mask));
    }
    for (int i=0; i<6; ++i) {
        PeDriveRte a = r;
        PeDriveInput in = frame(&a,4);
        in.phase.x[i] = -18;
        CHECK(step(&a,in,&o)==PE_OK && !o.request.valid && o.faults==PE_F_PHASE);
        CHECK(a.drive.over_phase==(1U<<i));
        a = r; in = frame(&a,4); in.identity[i]=(uint16_t)((i+1)%6);
        CHECK(step(&a,in,&o)==PE_OK && !o.request.valid && o.faults==PE_F_SENSOR);
    }
    PeDriveInput in = frame(&r,4);
    in.trip_mask = 2;
    CHECK(step(&r,in,&o)==PE_OK && o.faults==PE_F_TRIP);
    for (uint32_t k=5; k<8; ++k) {
        in = frame(&r,k);
        in.command.enable = false;
        in.command.reset = k==7;
        in.reset_authorized = true;
        CHECK(step(&r,in,&o)==PE_OK && !o.request.valid);
    }
    CHECK(o.mode==PE_INIT && !r.drive.latched && r.drive.first_cause==PE_F_TRIP);
    CHECK(step(&r,frame(&r,8),&o)==PE_OK && !o.request.valid);
    return 0;
}

static int commands(void)
{
    PeDriveRte r;
    PeDriveOutput o;
    CHECK(!startup(&r,&o,1));
    PeDriveInput in = frame(&r,4);
    in.command.sequence = 3;
    CHECK(step(&r,in,&o)==PE_OK && o.faults==PE_F_LINK && !o.request.valid);
    const PeDriveConfig c = ProductConfig_Default();
    CHECK(pe_drive_init(&r,&c,1,0,1)==PE_OK);
    const uint16_t levels[] = {0,0,0,1,3,0,3,3};
    for (uint32_t k = 0; k<8; ++k) {
        in = frame(&r,k);
        CHECK(pe_command_pair(levels[k],0,true,&in.command)==(k!=3));
        CHECK(step(&r,in,&o)==PE_OK && o.request.valid==(k==7));
        if (k==4) CHECK(o.mode==PE_STANDBY);
    }
    CHECK(!pe_command_pair(3,3,true,&in.command) && !in.command.valid);
    in = frame(&r,8);
    CHECK(!pe_command_pair(3,0,false,&in.command));
    CHECK(step(&r,in,&o)==PE_OK && o.faults==PE_F_LINK);
    in = frame(&r,9);
    in.command.enable = false;
    CHECK(step(&r,in,&o)==PE_OK && o.faults);
    in = frame(&r,10);
    in.command.enable = false;
    in.command.reset = in.reset_authorized = true;
    in.sample--;
    CHECK(step(&r,in,&o)==PE_OK && (o.faults & PE_F_FRAME) && (o.faults & PE_F_LINK));
    return 0;
}

/* C、U 同时达到持续过流阈值，两桥时间不同，确认边沿相差一拍。 */
static int phase_evidence(void)
{
    PeDriveRte r;
    const PeDriveConfig c = ProductConfig_Default();
    CHECK(pe_drive_init(&r,&c,1,0,1)==PE_OK);
    PeDriveOutput out = {0};
    PeDriveInput in = frame(&r,0);
    in.offsets_ok = false;
    in.valid_mask = 55;
    in.phase.x[2] = c.instant;
    CHECK(!CtrlSw_Check(&r.drive,&r.active,&in,&out) && out.faults==PE_F_SENSOR);
    CHECK(r.drive.bad_phase==8 && !r.drive.over_phase);
    for (int i=0; i<6; ++i) CHECK(r.drive.phase[i].timer==PE_TIMER_IDLE);

    r.drive.mode = PE_STANDBY;
    for (uint32_t k=1; k<=4; ++k) {
        in = frame(&r,k);
        in.command.enable = false;
        in.time.sample_us[0] = 100*k - 20;
        in.time.sample_us[1] = 100*k - (k==3 ? 11 : 10);
        in.phase.x[2] = c.sustained;
        in.phase.x[3] = -c.sustained;
        CHECK(!CtrlSw_Check(&r.drive,&r.active,&in,&out));
        if (k==1) {
            for (int i=0; i<6; ++i) {
                CHECK(r.drive.phase[i].start == (i<3 ? 80U : 90U));
                CHECK(r.drive.phase[i].timer == (i==2 || i==3 ? PE_TIMER_ON : PE_TIMER_OFF));
            }
        }
        CHECK(out.faults == (k<3 ? 0 : PE_F_PHASE));
        CHECK(r.drive.over_phase == (k<3 ? 0 : k==3 ? 4 : 12));
    }
    return 0;
}

static int electrical(void)
{
    CHECK(!phase_evidence());
    PeDriveRte r;
    PeDriveOutput o;
    CHECK(!startup(&r,&o,1));
    float value;
    CHECK(pe_adc_convert(2000,(PeAdc){4095,2048,-0.125f},&value) && value==6);
    CHECK(!pe_adc_convert(4096,(PeAdc){4095,2048,1},&value));
    PeDriveRte missing = r;
    PeDriveInput in = frame(&missing,4);
    PeWindowState w = pe_pc_window(&in);
    w.available_mask = 31;
    CHECK(pe_rte_fast_step(&missing,&in,&w,&o)==PE_OK && o.request.valid && missing.pwm.inhibited);
    CHECK(!o.faults && !missing.drive.latched && !missing.drive.first_cause);
    CHECK(!memcmp(r.pwm.compare,missing.pwm.compare,sizeof r.pwm.compare));
    CHECK(step(&missing,frame(&missing,5),&o)==PE_OK && o.request.valid && !missing.pwm.inhibited);
    PeDriveRte a = r;
    a.active.gains.kp.x[3] = NAN;
    CHECK(step(&a,frame(&a,4),&o)==PE_OK && o.faults==PE_F_CONTROL && !o.request.valid);
    for (int i=0;i<4;++i) CHECK(a.drive.current.integral.x[i]==0);
    a = r; a.active.gains.kp.x[1] = 4;
    CHECK(step(&a,frame(&a,4),&o)==PE_OK && o.request.valid && o.unresolved);
    CHECK(o.modulation.scale<1 && NEAR(o.control.next.x[1],0.2));
    CHECK(step(&a,frame(&a,5),&o)==PE_OK && o.unresolved && !o.request.valid);
    return 0;
}

static int speed(void)
{
    PeDriveRte r;
    PeDriveOutput o;
    PeDriveConfig c = ProductConfig_Default();
    c.speed_rate = 200000;
    CHECK(pe_drive_init(&r,&c,1,0,1)==PE_OK);
    PeDriveInput in = frame(&r,0);
    PeSpeed s = {0};
    in.command.target = 120;
    CHECK(SpdCtrl_Exec(&s,&r.active,&in,c.search.torque,100) && NEAR(s.torque,1));
    s.torque_ramp = 6;
    float torque;
    r.active.config.torque_rate = 10000;
    CHECK(TrqCmd_Exec(&s,&r.active,c.search.torque,6,&torque) && torque==3);
    CHECK(!TrqCmd_Exec(&s,&r.active,(PeRange){1,3},2,&torque));
    for (uint32_t k=0; k<=20; ++k) {
        in = frame(&r,k); in.command.source = PE_SPEED; in.command.target = 10;
        CHECK(step(&r,in,&o)==PE_OK && !o.faults);
        CHECK(o.speed_called==(k==9 || k==19));
        CHECK(o.request.valid==(k>=9));
        if (k>=19) CHECK(o.command.origin==19 && o.command.event==k);
    }
    return 0;
}

static int bootstrap(void)
{
    PeDriveRte r;
    PeDriveOutput o;
    PeDriveConfig c = ProductConfig_Default();
    c.bootstrap = true;
    CHECK(pe_drive_init(&r,&c,1,0,1)==PE_OK);
    for (uint32_t k=0; k<=18; ++k) {
        PeDriveInput in = frame(&r,k);
        in.bootstrap_id = 3;
        in.charging_mask = k>=5 ? 3 : 1;
        in.exited_mask = k>=17 ? 3 : 0;
        CHECK(step(&r,in,&o)==PE_OK && !o.faults);
        CHECK((o.request.gate==PE_GATE_BOOT)==(k>=3 && k<15));
        CHECK(o.request.valid==(k==18) && r.pwm.inhibited==(k!=18));
    }
    return 0;
}

static int calibration(void)
{
    PeDriveConfig c = ProductConfig_Default();
    PeDriveRte r;
    PeDriveOutput o;
    c.motor = (MtrId_t)99;
    CHECK(pe_drive_init(&r,&c,1,0,1)==PE_INVALID && r.pwm.inhibited);
    c = ProductConfig_Default();
    CHECK(pe_drive_init(&r,&c,1,0,1)==PE_OK);
    for (uint32_t k=0;k<3;++k) CHECK(step(&r,frame(&r,k),&o)==PE_OK);
    PeCalibration q = {1,1,1,true,PE_EDIT,0.3f,{{2,2,2,2}},0};
    CHECK(pe_calibrate(&r,q)==PE_IDLE && r.active.machine.resistance==0.1f);
    q.id++; q.action=PE_APPLY;
    CHECK(pe_calibrate(&r,q)==PE_READY && r.active.version==1);
    PeDriveRte interrupted = r;
    PeDriveInput in = frame(&r,3); in.command.enable=false;
    PeDriveRte staged = r;
    PeDriveInput prepared;
    const PeWindowState w = pe_pc_window(&in);
    CHECK(pe_rte_begin(&staged,&in,&w,&o,&prepared)==PE_OK && prepared.version==2);
    CHECK(CtrlSw_Exec(&staged.drive,&staged.active,&prepared,staged.speed_due,&o)==PE_OK);
    CHECK(pe_rte_finish(&staged,&prepared,&w,&o,PE_OK)==PE_OK && o.request.version==2);
    CHECK(pe_rte_fast_step(&r,&in,&w,&o)==PE_OK && r.cal.status==PE_APPLIED && r.active.version==2);
    CHECK(in.version==1 && !o.faults && r.calls==staged.calls);
    CHECK(r.cal.applied_event==3 && r.active.machine.resistance==0.3f && o.request.version==2);
    CHECK(pe_calibrate(&r,q)==PE_APPLIED && r.active.version==2);
    in.trip_mask = 1;
    CHECK(step(&interrupted,in,&o)==PE_OK && interrupted.cal.status==PE_DENIED);
    CHECK(interrupted.active.version==1 && interrupted.active.machine.resistance==0.1f);
    CHECK(pe_motor_select(&r,MTR_DTPPMSM_02,400,false,true)==PE_REJECTED);
    CHECK(pe_motor_select(&r,MTR_DTPPMSM_02,400,true,true)==PE_OK && !r.acquired);
    CHECK(NEAR(r.active.machine.inductance.x[0],0.0025) && NEAR(r.active.machine.inductance.x[3],0.002));
    for (uint32_t k=4;k<7;++k) {
        in=frame(&r,k); in.command.enable=false;
        CHECK(step(&r,in,&o)==PE_OK && !o.request.valid);
    }
    CHECK(pe_motor_select(&r,MTR_DTPPMSM_01,700,true,true)==PE_OK);
    CHECK(r.active.machine.resistance==0.1f && r.active.version==4);
    return 0;
}

/* 用有效旧请求和非零诊断预填输出，检查各独立入口和提前返回。 */
static const PeDriveOutput stale = {
    .request = {.gate=PE_GATE_PWM, .valid=true, .permit=true, .duty={{1,2,3,4,5,6}}},
    .command = {.valid=true, .event=99}, .loop_called=true, .speed_called=true,
    .faults=PE_F_BUS, .limited=true, .unresolved=true
};

static bool cleared(const PeDriveOutput *o)
{
    for (int i=0; i<6; ++i) if (o->request.duty.x[i]!=0) return false;
    return !o->request.valid && !o->request.permit && o->request.gate==PE_GATE_OFF &&
           !o->command.valid && !o->command.event && !o->loop_called && !o->speed_called &&
           !o->limited && !o->unresolved;
}

static int snapshot(void)
{
    PeDriveRte r;
    PeDriveOutput o = stale;
    const PeDriveConfig c = ProductConfig_Default();
    CHECK(pe_drive_init(&r,&c,1,0,1)==PE_OK);
    PeDriveInput in = frame(&r,0), prepared = {.event=77};
    PeWindowState w = pe_pc_window(&in);
    in.present = false;
    CHECK(pe_rte_begin(&r,&in,&w,&o,&prepared)==PE_WAIT);
    CHECK(o.waiting && cleared(&o) && !o.faults && prepared.event==77 && !r.calls);
    o = stale;
    CHECK(CtrlSw_Exec(&r.drive,&r.active,NULL,false,&o)==PE_INVALID && cleared(&o) && !o.faults);
    CHECK(!startup(&r,&o,1));
    o = stale;
    CHECK(step(&r,frame(&r,3),&o)==PE_DUPLICATE && cleared(&o) && !o.faults && r.calls==4);
    in = frame(&r,4);
    w = pe_pc_window(&in);
    PeDriveRte bad = r;
    o = stale;
    CHECK(pe_rte_begin(&bad,&in,&w,&o,NULL)==PE_INVALID && cleared(&o) && !o.faults && bad.pwm.inhibited);
    bad = r;
    CHECK(pe_rte_fast_step(&bad,&in,&w,NULL)==PE_INVALID && !bad.drive.latched);
    CHECK(!bad.drive.first_cause && bad.pwm.inhibited);
    bad = r;
    in.reset_authorized = true;
    w.faults = PE_F_TRIP;
    CHECK(pe_rte_begin(&bad,&in,&w,&o,&prepared)==PE_OK && !prepared.reset_authorized);
    CHECK(in.reset_authorized && bad.drive.latched==PE_F_TRIP);
    bad = r;
    CHECK(pe_rte_fast_step(&bad,&in,&w,&o)==PE_OK && in.reset_authorized);
    CHECK(o.faults==PE_F_TRIP && !o.request.valid);
    bad = r;
    w.faults = 0;
    in.version++;
    CHECK(pe_rte_begin(&bad,&in,&w,&o,&prepared)==PE_OK && prepared.version==in.version);
    CHECK(bad.drive.latched==PE_F_COMMAND && !prepared.reset_authorized);
    in = frame(&r,4);
    o = stale;
    w.available_mask = 0;
    CHECK(pe_rte_begin(&r,&in,&w,&o,&prepared)==PE_OK && cleared(&o) && !o.faults);
    in.command.target = 0;
    CHECK(prepared.command.target==1.2f && prepared.event==4);
    o = stale;
    CHECK(CtrlSw_Exec(&r.drive,&r.active,&prepared,r.speed_due,&o)==PE_OK);
    CHECK(!o.faults && o.request.valid && o.loop_called && !o.speed_called);
    CHECK(NEAR(o.command.point.current.x[1],2));
    CHECK(pe_rte_finish(&r,&prepared,&w,&o,PE_OK)==PE_OK);
    CHECK(o.mode==PE_RUN && !o.faults && r.pwm.inhibited);
    CHECK(o.request.valid && o.request.event==4 && !r.drive.first_cause);
    for (int i=0; i<PE_AXES; ++i) CHECK(r.drive.current.integral.x[i]==o.control.next.x[i]);
    /* 本拍仅禁止普通 PWM，已提交的积分保留。 */
    CHECK(step(&r,frame(&r,5),&o)==PE_OK && o.request.valid && !r.pwm.inhibited);
    CHECK(NEAR(o.control.voltage.x[1],2.2));
    PeSpeed speed_state = {0};
    PeMotion motion = {.ready=true};
    o = stale;
    in.command.source = PE_DIRECT;
    in.command.direct_authorized = true;
    in.command.direct = (PeDq){0,2};
    in.command.torque = (PeRange){-1,1};
    CHECK(!CurCmdGen_Exec(&r.active,&in,motion,&speed_state,&o.command));
    CHECK(!o.command.valid && !o.command.event && !o.command.point.estimate);
    CHECK(r.active.config.search.torque.high==c.search.torque.high);
    CurCtrl_Exec(&r.drive.current,&r.active,&in,PE_GATE_OFF,&o);
    CHECK(o.request.gate==PE_GATE_OFF && !o.request.permit && !o.request.valid);
    return 0;
}

/* A 故障后单独复位，B 的速度到期相位和四轴提交应与单独运行完全相同。 */
static int isolation(void)
{
    const PeDriveConfig c = ProductConfig_Default();
    PeDriveRte a, b, solo;
    PeDriveOutput x, y, expected;
    CHECK(pe_drive_init(&a,&c,11,0,1)==PE_OK);
    CHECK(pe_drive_init(&b,&c,22,0,1)==PE_OK);
    solo = b;
    for (uint32_t k=0; k<=20; ++k) {
        PeDriveInput ia = frame(&a,k), ib = frame(&b,k);
        ib.command.source = PE_SPEED;
        ib.command.target = 10;
        if (k==4) ia.trip_mask = 1;
        if (k>=5 && k<=8) {
            ia.command.enable = false;
            ia.reset_authorized = true;
            ia.command.reset = k==7;
        }
        x = y = stale;
        CHECK(step(&solo,ib,&expected)==PE_OK);
        CHECK(step(&a,ia,&x)==PE_OK && step(&b,ib,&y)==PE_OK);
        if (k==4) CHECK(x.faults==PE_F_TRIP && !x.request.valid);
        if (k==7) CHECK(x.mode==PE_INIT && !a.drive.latched && a.drive.first_cause==PE_F_TRIP);
        CHECK(!y.faults && !b.drive.first_cause && y.request.instance==22 && x.request.instance==11);
        CHECK(y.speed_called==(k==9 || k==19) && y.request.valid==(k>=9));
        if (y.speed_called) CHECK(y.command.origin==k && y.command.torque_read==b.drive.speed.torque);
        CHECK(!memcmp(b.pwm.compare,solo.pwm.compare,sizeof b.pwm.compare));
        CHECK(b.calls==k+1 && b.counter==solo.counter && b.pwm.inhibited==solo.pwm.inhibited);
        for (int i=0; i<6; ++i) CHECK(y.request.duty.x[i]==expected.request.duty.x[i]);
        for (int i=0; i<PE_AXES; ++i)
            CHECK(b.drive.current.integral.x[i]==solo.drive.current.integral.x[i]);
    }
    return 0;
}

static int qualification(void)
{
    PeDriveConfig c = ProductConfig_Default();
    PeDriveRte r;
    PeDriveOutput o;
    PeDriveParam p;
    CHECK(AswParam_Build(&c,7,&p) && p.derived_version==7);
    c.bridge[1].duty = (PeRange){0.6f,0.5f};
    CHECK(!AswParam_Build(&c,8,&p) && p.version==7 && p.derived_version==7);
    CHECK(pe_drive_init(&r,&c,1,0,1)==PE_INVALID && (r.drive.latched&PE_F_CONFIG));
    CHECK(!r.initialized && !r.drive.param.valid && r.pwm.inhibited);
    c = ProductConfig_Default();
    c.search.count = 2;
    c.search.points[1] = NAN;
    CHECK(!AswParam_Build(&c,8,&p));
    c = ProductConfig_Default();
    c.period_us = 2000000;
    c.timeout_us = 6000000;
    c.command_us = 30000000;
    c.speed_rate = FLT_MAX;
    CHECK(!AswParam_Build(&c,8,&p));
    c = ProductConfig_Default();
    c.ki.x[3] = INFINITY;
    CHECK(!AswParam_Build(&c,8,&p));
    CHECK(!startup(&r,&o,1));
    CHECK(step(&r,frame(&r,4),&o)==PE_OK && !r.pwm.inhibited);
    for (int n=0; n<6; ++n) {
        PeDriveRte b = r;
        PeDriveInput in = frame(&b,5);
        if (n==0) b.drive.param.valid = false;
        if (n==1) b.drive.param.instance++;
        if (n==2) b.drive.param.motor = MTR_DTPPMSM_02;
        if (n==3) b.drive.param.version++;
        if (n==4) b.active.derived_version++;
        if (n==5) { in.trip_mask = 1; b.drive.param.valid = false; }
        o = stale;
        CHECK(step(&b,in,&o)==PE_REJECTED && o.mode==PE_FAILURE);
        CHECK(o.faults==(PE_F_CONFIG|(n==5 ? PE_F_TRIP : 0)) && cleared(&o));
        CHECK(b.pwm.inhibited);
        CHECK(b.calls==r.calls && !b.drive.current.previous);
        CHECK(!b.drive.param.valid && b.drive.first_event==5);
        b.drive.param = r.drive.param;
        b.active = r.active;
        in.command.enable = false;
        in.command.reset = in.reset_authorized = true;
        CHECK(step(&b,in,&o)==PE_OK && (o.faults&PE_F_CONFIG) && !o.request.valid);
    }
    c = ProductConfig_Default();
    c.bootstrap = true;
    CHECK(pe_drive_init(&r,&c,1,0,1)==PE_OK);
    for (uint32_t k=0; k<3; ++k) CHECK(step(&r,frame(&r,k),&o)==PE_OK);
    PeDriveInput in = frame(&r,3);
    r.drive.param.valid = false;
    CHECK(CtrlSw_Exec(&r.drive,&r.active,&in,false,&o)==PE_OK);
    CHECK(o.faults==PE_F_CONFIG && o.mode==PE_FAILURE && o.request.gate==PE_GATE_OFF);
    CHECK(!startup(&r,&o,1));
    in = frame(&r,4);
    PeDriveInput prepared;
    PeWindowState w = pe_pc_window(&in);
    CHECK(pe_rte_begin(&r,&in,&w,&o,&prepared)==PE_OK);
    CHECK(CtrlSw_Exec(&r.drive,&r.active,&prepared,r.speed_due,&o)==PE_OK && o.request.valid);
    r.drive.param.valid = false;
    CHECK(pe_rte_finish(&r,&prepared,&w,&o,PE_OK)==PE_REJECTED);
    CHECK(!o.request.valid && r.pwm.inhibited && o.faults==PE_F_CONFIG);
    return 0;
}

static int publication(void)
{
    const PeDriveConfig c = ProductConfig_Default();
    PeDriveRte r;
    PeDriveOutput o;
    CHECK(pe_drive_init(&r,&c,1,0,1)==PE_OK);
    for (uint32_t k=0; k<3; ++k) CHECK(step(&r,frame(&r,k),&o)==PE_OK);
    PeCalibration q = {2,1,1,true,PE_EDIT,0.3f,{{2,2,2,2}},0};
    CHECK(pe_cal_request(&r,q)==PE_DENIED);
    q.instance=1; q.base=2;
    CHECK(pe_cal_request(&r,q)==PE_DENIED);
    q.base=1; q.kp.x[3]=NAN;
    CHECK(pe_calibrate(&r,q)==PE_DENIED);
    q.id++; q.action=PE_APPLY;
    CHECK(pe_calibrate(&r,q)==PE_DENIED && CtrlSw_ParamValid(&r.drive,&r.active));
    q.id++; q.action=PE_EDIT; q.kp.x[3]=2;
    CHECK(pe_cal_request(&r,q)==PE_QUEUED);
    q.kp.x[3]=9;
    q.id++;
    CHECK(pe_cal_request(&r,q)==PE_DENIED);
    CHECK(pe_motor_select(&r,MTR_DTPPMSM_02,300,true,true)==PE_REJECTED);
    for (uint32_t k=3; k<6; ++k) {
        CHECK(step(&r,pe_pc_frame(&r,k,k*100),&o)==PE_OK && o.mode==PE_STANDBY);
        CHECK(r.active.version==1 && r.calls==k+1 && r.cal.status==PE_QUEUED);
    }
    CHECK(pe_cal_idle(&r)==PE_IDLE && r.cal.pending.gains.kp.x[3]==2);
    q.action=PE_APPLY;
    CHECK(pe_calibrate(&r,q)==PE_READY && r.active.version==1 && r.drive.param.version==1);
    CHECK(r.cal.pending.version==2 && r.cal.pending.derived_version==2);
    for (int i=0; i<6; ++i) {
        PeDriveRte b = r;
        if (i==0) b.cal.request.authorized=false;
        if (i==1) b.cal.request.instance++;
        if (i==2) b.cal.request.id++;
        if (i==3) b.cal.base++;
        if (i==4) b.cal.pending.derived_version++;
        if (i==5) b.cal.pending.config.motor=MTR_DTPPMSM_02;
        CHECK(step(&b,pe_pc_frame(&b,6,600),&o)==PE_OK && b.cal.status==PE_DENIED);
        CHECK(!o.faults && b.active.version==1 && CtrlSw_ParamValid(&b.drive,&b.active));
    }
    PeDriveRte lost = r;
    lost.drive.param.valid=false;
    CHECK(step(&lost,frame(&lost,6),&o)==PE_REJECTED && o.faults==PE_F_CONFIG);
    CHECK(lost.cal.status==PE_DENIED && !o.request.permit && lost.active.version==1);
    CHECK(step(&r,pe_pc_frame(&r,6,600),&o)==PE_OK && r.cal.status==PE_APPLIED);
    CHECK(r.active.machine.resistance==0.3f && r.active.gains.kp.x[3]==2 && o.request.version==2);
    CHECK(r.cal.applied_event==6 && r.drive.param.version==2 && r.active.derived_version==2);
    CHECK(pe_motor_select(&r,MTR_DTPPMSM_02,700,true,true)==PE_OK);
    CHECK(r.drive.param.motor==MTR_DTPPMSM_02 && r.drive.param.version==3 && !r.acquired);
    return 0;
}

static int rate_update(void)
{
    const PeDriveConfig c = ProductConfig_Default();
    PeDriveRte r;
    PeDriveOutput o;
    CHECK(pe_drive_init(&r,&c,1,0,1)==PE_OK);
    for (uint32_t k=0; k<9; ++k) {
        PeDriveInput in = frame(&r,k);
        in.command.source = PE_SPEED;
        in.command.target = 120;
        CHECK(step(&r,in,&o)==PE_OK && !o.speed_called);
    }
    PeCalibration q = {1,1,1,true,PE_EDIT,0.3f,{{2,2,2,2}},0};
    CHECK(pe_calibrate(&r,q)==PE_IDLE);
    q.id++; q.action=PE_APPLY;
    CHECK(pe_calibrate(&r,q)==PE_DENIED);
    q.id++; q.action=PE_SPEED_RATE; q.speed_rate=5000;
    CHECK(pe_calibrate(&r,q)==PE_DENIED);
    q = (PeCalibration){.instance=1,.id=4,.base=1,.authorized=true,
                        .action=PE_SPEED_RATE,.speed_rate=20000};
    CHECK(pe_calibrate(&r,q)==PE_DENIED);
    q.id++; q.speed_rate=5000;
    CHECK(pe_cal_request(&r,q)==PE_QUEUED);
    PeDriveRte late = r;
    CHECK(pe_cal_idle(&r)==PE_READY && r.active.version==1);
    PeDriveRte before = r, after = r;
    PeDriveInput in = frame(&r,9);
    in.command.source = PE_SPEED;
    in.command.target = 120;
    PeWindowState w = pe_pc_window(&in);
    w.faults = PE_F_TRIP;
    CHECK(pe_rte_fast_step(&before,&in,&w,&o)==PE_OK && o.faults==PE_F_TRIP);
    CHECK(before.cal.status==PE_DENIED && before.active.version==1 && !o.request.valid);
    w.faults = 0; w.available_mask = 0;
    CHECK(pe_rte_fast_step(&after,&in,&w,&o)==PE_OK && !o.faults);
    CHECK(after.active.version==2 && after.cal.status==PE_APPLIED && after.pwm.inhibited);
    CHECK(step(&r,in,&o)==PE_OK && o.speed_called && o.command.origin==9);
    CHECK(r.cal.applied_event==9 && o.command.version==2 && o.request.version==2);
    CHECK(NEAR(r.drive.speed.ramp,5) && r.calls==10 && r.active.gains.kp.x[0]==1);
    CHECK(r.active.machine.resistance==0.1f && r.active.config.speed_rate==5000);
    CHECK(step(&late,in,&o)==PE_OK && o.speed_called && NEAR(late.drive.speed.ramp,10));
    CHECK(pe_cal_idle(&late)==PE_READY);
    for (uint32_t k=10; k<=19; ++k) {
        in = frame(&late,k);
        in.command.source = PE_SPEED;
        in.command.target = 120;
        CHECK(step(&late,in,&o)==PE_OK && !o.faults && o.speed_called==(k==19));
        CHECK(late.calls==k+1 && o.request.version==(k==19 ? 2U : 1U));
    }
    CHECK(late.cal.applied_event==19 && late.cal.status==PE_APPLIED);
    CHECK(NEAR(late.drive.speed.ramp,15) && o.command.origin==19 && o.command.version==2);
    return 0;
}

static int dynamic_limits(void)
{
    PeDriveRte r;
    PeDriveOutput o;
    CHECK(!startup(&r,&o,1));
    for (int i=0; i<8; ++i) {
        PeDriveRte b = r;
        PeDriveInput in = frame(&b,4);
        in.command.torque = (PeRange){-0.3f,0.6f};
        if (i==1) in.command.target=-1.2f;
        if (i==2) in.command.torque=(PeRange){0,0};
        if (i==3) in.command.torque.low=NAN;
        if (i==4) in.command.torque.high=INFINITY;
        if (i==5) in.command.target=NAN;
        if (i==6) in.command.torque=(PeRange){1,-1};
        if (i==7) in.dc[1]=b.active.config.bridge[1].dc_min;
        CHECK(step(&b,in,&o)==PE_OK);
        if (i<3) {
            CHECK(!o.faults && o.command.valid && o.command.point.derated && o.limited);
            CHECK(NEAR(o.command.point.estimate,i==0 ? 0.6 : i==1 ? -0.3 : 0));
        } else {
            CHECK(o.faults==(i==7 ? PE_F_UNDER : PE_F_COMMAND));
            CHECK(!o.request.valid && b.pwm.inhibited);
        }
    }
    PeSpeed speed = {.integral=0.5f};
    PeDriveInput in = frame(&r,4);
    CHECK(SpdCtrl_Exec(&speed,&r.active,&in,(PeRange){0,0},0));
    CHECK(speed.torque==0 && speed.limited && speed.integral==0.5f);
    return 0;
}

/* 从同一份已完成 ASW 的快照分别撤销许可、切换模式或破坏单相原值。 */
static int pwm_permission(void)
{
    PeDriveRte r;
    PeDriveOutput o;
    CHECK(!startup(&r,&o,1));
    const uint16_t old[6]={11,22,33,44,55,66};
    PeDriveInput in=frame(&r,4), prepared;
    PeWindowState w=pe_pc_window(&in);
    CHECK(pe_rte_begin(&r,&in,&w,&o,&prepared)==PE_OK);
    CHECK(CtrlSw_Exec(&r.drive,&r.active,&prepared,r.speed_due,&o)==PE_OK);
    CHECK(o.request.gate==PE_GATE_PWM && o.request.valid && o.request.permit);
    for (int i=0; i<15; ++i) {
        PeDriveRte b=r;
        PeDriveOutput q=o;
        memcpy(b.pwm.compare,old,sizeof old);
        if (i==0) q.request.valid=false;
        else if (i==1) q.request.permit=false;
        else if (i==2) q.request.gate=PE_GATE_OFF;
        else if (i==3) q.request.gate=PE_GATE_BOOT;
        else if (i==4) ++q.request.clock;
        else if (i==5) ++q.request.load_id;
        else if (i==6) ++q.request.event;
        else if (i==7) ++q.request.version;
        else if (i==8) ++q.request.instance;
        else q.request.duty.x[i-9]=nextafterf(0.1f,0);
        CHECK(pe_rte_finish(&b,&prepared,&w,&q,PE_OK)==PE_OK);
        CHECK(!q.faults && !b.drive.first_cause && b.pwm.inhibited);
        CHECK(!memcmp(b.pwm.compare,old,sizeof old));
    }
    CHECK(pe_rte_finish(&r,&prepared,&w,&o,PE_OK)==PE_OK && !r.pwm.inhibited);
    const uint16_t expected[6]={5000,6732,3268,6500,6500,3500};
    CHECK(!memcmp(r.pwm.compare,expected,sizeof expected));
    CHECK(CtrlSw_Exec(NULL,&r.active,&in,false,&o)==PE_INVALID && !o.request.valid);
    CHECK(CtrlSw_Exec(&r.drive,&r.active,&in,false,NULL)==PE_INVALID);
    CHECK(!CurCmdGen_Exec(NULL,&in,o.motion,&r.drive.speed,&o.command) && !o.command.valid);
    CHECK(!CurCmdGen_Exec(&r.active,&in,o.motion,&r.drive.speed,NULL));
    return 0;
}

/* 17 码、100 µs。把除法改为乘预存倒数会改变单精度末位和低通首值。 */
static int motion_division(void)
{
    const PeDriveConfig c=ProductConfig_Default();
    PeDriveParam p;
    CHECK(AswParam_Build(&c,1,&p));
    const float gap=17.0f*(PE_TAU_F/4096.0f);
    const float inverse=1.0f/p.period;
    CHECK(gap*inverse==260.7767333984375f);
    for (int sign=-1; sign<=1; sign+=2) {
        PeMotionState history={0};
        PeMotion m;
        const float start=sign>0 ? 0 : gap, end=sign>0 ? gap : 0;
        CHECK(MotionFbk_Upd(&history,&p,start,UINT32_MAX-49U,&m) && !m.ready);
        CHECK(MotionFbk_Upd(&history,&p,end,50,&m) && m.ready);
        CHECK(m.omega==sign*260.776763916015625f*p.machine.pairs);
        CHECK(m.rpm==sign*2490.234619140625f);
        CHECK(!MotionFbk_Upd(&history,&p,end,50,&m));
        CHECK(MotionFbk_Upd(&history,&p,end,150,&m) && m.ready && m.omega==0);
    }
    return 0;
}

int main(int argc, char **argv)
{
    if (argc!=2) return 2;
    if (!strcmp(argv[1],"trace")) return trace();
    if (!strcmp(argv[1],"timing")) return timing();
    if (!strcmp(argv[1],"motion_division")) return motion_division();
    if (!strcmp(argv[1],"pwm_permission")) return pwm_permission();
    if (!strcmp(argv[1],"admission")) return admission();
    if (!strcmp(argv[1],"commands")) return commands();
    if (!strcmp(argv[1],"electrical")) return electrical();
    if (!strcmp(argv[1],"speed")) return speed();
    if (!strcmp(argv[1],"bootstrap")) return bootstrap();
    if (!strcmp(argv[1],"calibration")) return calibration();
    if (!strcmp(argv[1],"snapshot")) return snapshot();
    if (!strcmp(argv[1],"isolation")) return isolation();
    if (!strcmp(argv[1],"qualification")) return qualification();
    if (!strcmp(argv[1],"publication")) return publication();
    if (!strcmp(argv[1],"rate_update")) return rate_update();
    if (!strcmp(argv[1],"dynamic_limits")) return dynamic_limits();
    return 2;
}
