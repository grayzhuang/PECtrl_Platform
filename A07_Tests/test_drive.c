/* SPDX-License-Identifier: Apache-2.0 */
#include "pe_drive_pc.h"
#include "pe_test.h"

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
    CHECK(step(&r,frame(&r,4),&o)==PE_OK && o.loop_called && !o.speed_called && r.pwm.accepted);
    CHECK(NEAR(o.command.point.current.x[1],2) && NEAR(o.control.voltage.x[1],2));
    CHECK(NEAR(r.drive.current.integral.x[1],0.2));
    const double duty[] = {0.5,0.5+sqrt(3.0)/10,0.5-sqrt(3.0)/10,0.65,0.65,0.35};
    for (int i=0; i<6; ++i) CHECK(NEAR(o.request.duty.x[i],duty[i]));
    PeDriveRte copy = r;
    CHECK(step(&r,frame(&r,4),&o)==PE_DUPLICATE && r.calls==5 && r.submissions==1);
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
    CHECK(pe_rte_fast_step(&copy,&in,&w,&o)==PE_OK && o.faults==PE_F_DEADLINE);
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

static int electrical(void)
{
    PeDriveRte r;
    PeDriveOutput o;
    CHECK(!startup(&r,&o,1));
    float value;
    CHECK(pe_adc_convert(2000,(PeAdc){4095,2048,-0.125f},&value) && value==6);
    CHECK(!pe_adc_convert(4096,(PeAdc){4095,2048,1},&value));
    for (int n=0; n<3; ++n) {
        PeDriveRte a = r;
        PeDriveInput in = frame(&a,4);
        PeWindowState w = pe_pc_window(&in);
        if (n==0) w.available_mask=31;
        if (n==1) w.late=true;
        if (n==2) w.late_after_abc=true;
        CHECK(pe_rte_fast_step(&a,&in,&w,&o)==PE_OK && o.request.valid && a.pwm.inhibited);
        CHECK(!a.submissions && a.pwm.written==(n==2?7:0));
        CHECK(o.faults==(n==0?PE_F_DRIVER:(n==1?PE_F_DEADLINE:PE_F_DRIVER|PE_F_DEADLINE)));
        CHECK(step(&a,frame(&a,5),&o)==PE_OK && !o.request.valid && a.drive.current.integral.x[1]==0);
    }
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
        CHECK(o.request.valid==(k==18));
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
    PeCalibration q = {1,1,1,true,PE_EDIT,0.3f,{{2,2,2,2}}};
    CHECK(pe_calibrate(&r,q)==PE_IDLE && r.active.machine.resistance==0.1f);
    q.id++; q.action=PE_APPLY;
    CHECK(pe_calibrate(&r,q)==PE_READY && r.active.version==1);
    PeDriveRte interrupted = r;
    PeDriveInput in = frame(&r,3); in.command.enable=false;
    CHECK(step(&r,in,&o)==PE_OK && r.cal.status==PE_APPLIED && r.active.version==2);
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

int main(int argc, char **argv)
{
    if (argc!=2) return 2;
    if (!strcmp(argv[1],"trace")) return trace();
    if (!strcmp(argv[1],"timing")) return timing();
    if (!strcmp(argv[1],"admission")) return admission();
    if (!strcmp(argv[1],"commands")) return commands();
    if (!strcmp(argv[1],"electrical")) return electrical();
    if (!strcmp(argv[1],"speed")) return speed();
    if (!strcmp(argv[1],"bootstrap")) return bootstrap();
    if (!strcmp(argv[1],"calibration")) return calibration();
    return 2;
}
