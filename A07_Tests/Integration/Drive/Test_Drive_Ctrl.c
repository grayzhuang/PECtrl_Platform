/* SPDX-License-Identifier: Apache-2.0 */
#include "Drive_PC.h"
#if PE_INTEGRATION_TEST
#include "Drive_Ctrl_Internal.h"
#endif
#include "Test_Intf.h"
#include "StateZero.h"
#include <float.h>

static const float test_bus[2] = {48,48};

static PeDriveInput frame(const PeDriveRte *r, uint32_t k)
{
    PeDriveInput in = pe_pc_frame(r,k,k*100U,test_bus,3);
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
    CHECK(o->mode==PE_RUN && r->drive.control.current.previous);
    return 0;
}

/* 同一套阈值，两个独立采样时钟、方向、首发事件和锁存来源。 */
static int bus_protection(void)
{
    PeDriveConfig c=ProductConfig_Default();
    PeDriveParam p;
    PeDriveRte r;
    PeDriveOutput o;
    CHECK(c.common_flt.Dc_Bus_Under_Volt==25 && c.common_flt.Dc_Bus_Over_Volt==60);
    CHECK(!c.common_flt.on_us && !c.common_flt.off_us && c.mod.Dc_Bus_Volt_Min==24);
    const float bad[][3]={{0,60,24},{25,25,24},{61,60,24},{NAN,60,24},
                          {25,INFINITY,24},{25,60,0},{25,60,NAN},{25,60,INFINITY}};
    for (unsigned i=0;i<sizeof bad/sizeof bad[0];++i) {
        PeDriveConfig b=c;
        b.common_flt.Dc_Bus_Under_Volt=bad[i][0];
        b.common_flt.Dc_Bus_Over_Volt=bad[i][1];
        b.mod.Dc_Bus_Volt_Min=bad[i][2];
        CHECK(!AswParam_Build(&b,1,&p));
    }
    /* 初始化的零与实测的零由采样质量区分。 */
    CHECK(pe_drive_init(&r,&c,1,0,1)==PE_OK);
    const float zero[2]={0,0};
    CHECK(step(&r,pe_pc_frame(&r,0,0,zero,0),&o)==PE_WAIT && !r.acquired && !r.drive.latched);
    CHECK(step(&r,pe_pc_frame(&r,1,100,zero,3),&o)==PE_OK && r.acquired);
    CHECK(o.faults==PE_F_UNDER && r.drive.bus_latched==0x28 && r.pwm.inhibited);

    const float boundary[]={0,10,24,24.5f,nextafterf(25,0),25,nextafterf(25,INFINITY),
                            nextafterf(60,0),60,nextafterf(60,INFINITY)};
    for (unsigned j=0;j<2;++j) {
        for (unsigned i=0;i<sizeof boundary/sizeof boundary[0];++i) {
            CHECK(pe_drive_init(&r,&c,1,0,1)==PE_OK);
            float v[2]={30,30};
            v[j]=boundary[i];
            const uint32_t reason=i<6 ? PE_F_UNDER : i>=8 ? PE_F_OVER : 0;
            const unsigned source=i<6 ? (8U<<(2*j)) : i>=8 ? (16U<<(2*j)) : 0;
            CHECK(step(&r,pe_pc_frame(&r,0,0,v,3),&o)==PE_OK && o.faults==reason);
            CHECK(r.drive.bus_latched==source && r.pwm.inhibited);
        }
    }
    const float pair[][2]={{23,23},{61,61},{23,61},{61,23}};
    const unsigned bits[]={0x28,0x50,0x48,0x30};
    for (int i=0;i<4;++i) for (int j=0;j<2;++j) {
        CHECK(!startup(&r,&o,1));
        CHECK(step(&r,pe_pc_frame(&r,4,400,pair[i],3),&o)==PE_OK);
        CHECK(r.drive.bus_latched==bits[i] && r.pwm.inhibited && !o.request.valid);
        for (int b=0;b<2;++b) {
            const PeBusFault *fb=&r.drive.bus[b];
            CHECK((pair[i][b]<25 ? fb->first_under_event : fb->first_over_event)==4);
        }
        float partial[]={pair[i][0],pair[i][1]};
        partial[j]=48;
        CHECK(step(&r,pe_pc_frame(&r,5,500,partial,3),&o)==PE_OK);
        CHECK(r.drive.bus[j].under.release_ok && r.drive.bus[j].over.release_ok);
        CHECK(!(r.drive.bus[1-j].under.release_ok && r.drive.bus[1-j].over.release_ok));
        CHECK(r.drive.bus_latched==bits[i] && r.pwm.inhibited);
        for (uint32_t k=6;k<=9;++k) {
            PeDriveInput v=pe_pc_frame(&r,k,k*100,test_bus,3);
            v.command.reset=k==7 || k==9;
            v.reset_authorized=k==9;
            CHECK(step(&r,v,&o)==PE_OK && r.pwm.inhibited);
            CHECK(r.drive.bus_latched==(k<9 ? bits[i] : 0));
        }
        CHECK(!r.drive.latched && o.mode==PE_INIT);
    }
    /* 只在此项启用 200 µs 确认时间。错开一拍后再交换两桥。 */
    c.common_flt.on_us=c.common_flt.off_us=200;
    for (int high=0;high<2;++high) for (int j=0;j<2;++j) {
        CHECK(pe_drive_init(&r,&c,1,0,1)==PE_OK);
        const float trip=high ? 61.0f : 23.0f;
        for (uint32_t k=0;k<=3;++k) {
            float v[2]={30,30};
            if (k<2) v[1-j]=trip;
            if (k>=1) v[j]=trip;
            PeDriveInput in=pe_pc_frame(&r,k,k*100,v,3);
            CHECK(step(&r,in,&o)==PE_OK);
            CHECK(r.drive.bus_latched==(k<3 ? 0 : (8U<<(2*j+high))));
            CHECK(o.faults==(k<3 ? 0 : high ? PE_F_OVER : PE_F_UNDER));
            if (k==1) {
                PeBusFault copy[2];
                memcpy(copy,r.drive.bus,sizeof copy);
                CHECK(step(&r,in,&o)==PE_DUPLICATE && !memcmp(copy,r.drive.bus,sizeof copy));
            }
        }
        const PeBusFault *f=&r.drive.bus[j];
        const PeConfirm *state=high ? &f->over : &f->under;
        CHECK((high ? f->first_over_event : f->first_under_event)==3);
        for (uint32_t k=4;k<=8;++k) {
            PeDriveInput in=pe_pc_frame(&r,k,k*100,test_bus,3);
            if (k==5) in.bus_mask=(uint16_t)(1U<<(1-j));
            CHECK(step(&r,in,&o)==PE_OK && r.pwm.inhibited);
            CHECK(state->release_ok==(k==8) && state->confirmed==(k<8));
        }
    }
    PeDriveRte second;
    CHECK(pe_drive_init(&r,&c,1,0,1)==PE_OK && pe_drive_init(&second,&c,2,0,1)==PE_OK);
    for (uint32_t k=0;k<=3;++k) {
        PeDriveInput in=pe_pc_frame(&r,k,k*100,pair[2],3);
        if (k==1) in.bus_mask=2;
        CHECK(step(&r,in,&o)==PE_OK);
        if (k>=1) CHECK(o.faults & PE_F_BUS);
        CHECK(r.drive.bus_latched==(k>=2 ? 0x40 : 0));
        CHECK(step(&second,pe_pc_frame(&second,k,k*100,test_bus,3),&o)==PE_OK);
        CHECK(!o.faults && !second.drive.bus_latched);
    }
    CHECK(r.drive.bus[1].first_over_event==2);
    return 0;
}

static int trace(void)
{
    PeDriveRte r;
    PeDriveOutput o;
    CHECK(!startup(&r,&o,1));
    CHECK(step(&r,frame(&r,4),&o)==PE_OK && o.loop_called && !o.speed_called && !r.pwm.inhibited);
    CHECK(NEAR(o.command.point.current.x[1],2) && NEAR(o.control.voltage.x[1],2));
    CHECK(NEAR(r.drive.control.current.integral.x[1],0.2));
    const double duty[] = {0.5,0.5+sqrt(3.0)/48,0.5-sqrt(3.0)/48,
                           0.5+1.5/48,0.5+1.5/48,0.5-1.5/48};
    for (int i=0; i<6; ++i) CHECK(NEAR(o.request.duty.x[i],duty[i]));
    PeDriveRte copy = r;
    CHECK(step(&r,frame(&r,4),&o)==PE_DUPLICATE && r.calls==5 && !r.pwm.inhibited);
    CHECK(!memcmp(r.pwm.compare,copy.pwm.compare,sizeof r.pwm.compare));
    CHECK(NEAR(r.drive.control.current.integral.x[1],0.2));
    CHECK(step(&r,frame(&r,5),&o)==PE_OK && NEAR(o.control.voltage.x[1],2.2));
    CHECK(NEAR(r.drive.control.current.integral.x[1],0.4));
    PeDriveInput in = frame(&copy,5);
    in.valid_mask = 31;
    CHECK(step(&copy,in,&o)==PE_OK && o.faults==PE_F_SENSOR && !o.loop_called);
    CHECK(!o.request.valid && copy.drive.control.current.integral.x[1]==0 && copy.pwm.inhibited);
    CHECK(NEAR(r.drive.control.current.integral.x[1],0.4));
    in = frame(&r,6);
    in.command.target = 0;
    r.drive.control.current.integral = (PeAxes){{0}};
    CHECK(step(&r,in,&o)==PE_OK && o.request.valid && o.request.duty.x[5]==0.5f);
    in = frame(&r,7); in.command.source = PE_DIRECT; in.command.direct_authorized = true;
    CHECK(step(&r,in,&o)==PE_OK && !o.request.valid && !r.drive.control.current.previous);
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
    CHECK(!first.acquired && !first.calls && first.pwm.inhibited);
    CHECK(step(&first,in,&o)==PE_OK && first.acquired && first.calls==1 && !o.faults);
    CHECK(step(&first,in,&o)==PE_DUPLICATE && first.calls==1);
    in.present = false;
    CHECK(step(&r,in,&o)==PE_WAIT && !r.calls);
    in = pe_pc_frame(&r,1,c.timeout_us,test_bus,3);
    CHECK(step(&r,in,&o)==PE_REJECTED && o.faults==PE_F_FRAME && !r.calls);
    in = pe_pc_frame(&r,2,c.timeout_us+100,test_bus,3);
    CHECK(step(&r,in,&o)==PE_REJECTED && !r.calls);
    in = pe_pc_frame(&r,3,c.timeout_us+200,test_bus,3);
    in.command.reset = in.reset_authorized = true;
    CHECK(step(&r,in,&o)==PE_WAIT && !r.calls && !r.drive.latched);
    CHECK(step(&r,pe_pc_frame(&r,4,c.timeout_us+300,test_bus,3),&o)==PE_OK && o.mode==PE_INIT);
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
    PeTiming wrapped = t;
    wrapped.position_us-=100U;
    wrapped.load_us-=100U;
    for (int j=0;j<2;++j) {
        wrapped.sample_us[j]-=100U;
        wrapped.center_us[j]-=100U;
    }
    PeAngles across;
    CHECK(PhaseAngle_Calc(&r.active,&wrapped,m,&across));
    CHECK(!memcmp(&across,&a,sizeof a));
    PeDriveParam standalone;
    c.prediction_us = 205;
    CHECK(AswParam_Build(&c,1,&standalone));
    CHECK(!PhaseAngle_Calc(&standalone,&t,m,&a));
    /* 采样、作用中心分别同刻或错开，和独立角数组变换交叉核对。 */
    for (int j=0; j<4; ++j) {
        PeDriveRte trial;
        CHECK(!startup(&trial,&o,1));
        PeDriveInput v=frame(&trial,4);
        v.mechanical=0.0025f;
        v.phase=(PePhases){{1,-2,1,-1,0.5f,0.5f}};
        v.time.sample_us[0]-=20;
        v.time.sample_us[1]-=(j&1) ? 10 : 20;
        if (j&2) v.time.center_us[1]+=10;
        CHECK(step(&trial,v,&o)==PE_OK && o.request.valid && !o.faults);
        CHECK(PhaseAngle_Calc(&trial.active,&v.time,o.motion,&a));
        PeAxes expected;
        PePhases phase;
        PeModulation mod;
        CHECK(pe_phase_to_axes(&v.phase,a.sample,&expected));
        CHECK(pe_axes_to_phase(&o.control.voltage,a.center,&phase));
#if PE_INTEGRATION_TEST
        CHECK(IT_current.instance==v.instance && IT_current.event==v.event);
        CHECK(IT_current.sampled && IT_current.transformed);
        CHECK(IT_current.same_sample==!(j&1) && IT_current.same_center==!(j&2));
        CHECK(IT_current.sample==a.sample[0] && IT_current.center==a.center[0]);
        for (int i=0;i<6;++i) CHECK(NEAR(IT_current.voltage.x[i],phase.x[i]));
#endif
        CHECK(pe_modulate(&phase,c.bridge,v.Dc_Bus_Volt_Meas,c.mod.Dc_Bus_Volt_Min,&mod));
        for (int i=0;i<4;++i) CHECK(NEAR(o.feedback.x[i],expected.x[i]));
        for (int i=0;i<6;++i) CHECK(NEAR(o.request.duty.x[i],mod.duty.x[i]));
        if (j&1) CHECK(!memcmp(&o.feedback,&expected,sizeof expected));
        if (j&2) CHECK(!memcmp(&o.request.duty,&mod.duty,sizeof mod.duty));
    }
    c = ProductConfig_Default();
    c.period_us = 1000; c.speed_div = 1; c.speed_phase = 0;
    CHECK(AswParam_Build(&c,1,&standalone));
    PeMotionState s = {0};
    CHECK(MotionFbk_Upd(&s,&standalone,359*PE_PI_F/180,0,&m) && !m.ready);
    CHECK(MotionFbk_Upd(&s,&standalone,PE_PI_F/180,1000,&m) && fabs(m.rpm-333.333)<0.01);
    CHECK(!MotionFbk_Upd(&s,&standalone,PE_PI_F/180,1000,&m));
    CHECK(!MotionFbk_Upd(&s,&standalone,PE_PI_F+PE_PI_F/180,2000,&m));

    /* 只走独立预测入口。极宽窗口和非量化机械角可令第二套绕组单独越界。 */
    c=ProductConfig_Default();
    c.prediction_us=UINT32_MAX;
    CHECK(AswParam_Build(&c,1,&standalone));
    PeMotionState fine={0};
    CHECK(MotionFbk_Upd(&fine,&standalone,4.68e-6f,0,&m));
    CHECK(MotionFbk_Upd(&fine,&standalone,0,100,&m) && m.ready);
    PeTiming early={100,{50,50},200,{250,250},1,1};
    const float sample=m.angle+m.omega*standalone.sample_s;
    CHECK(isfinite(pe_angle_wrap(sample)) && !isfinite(pe_angle_wrap(sample-standalone.shift)));
    CHECK(!PhaseAngle_Calc(&standalone,&early,m,&a));
    c.prediction_us=250;
    CHECK(AswParam_Build(&c,1,&standalone) && PhaseAngle_Calc(&standalone,&early,m,&a));
    return 0;
}

static int admission_edges(void)
{
    const PeDriveConfig c=ProductConfig_Default();
    PeDriveRte blank={0}, r;
    PeDriveOutput o={0};
    CHECK(pe_drive_init(&r,&c,1,0,1)==PE_OK);
    PeDriveInput good=frame(&r,0), prepared;
    const PeWindowState w=pe_pc_window(&good);
    for (int i=0;i<5;++i) {
        PeDriveRte *target=i==0?NULL:i==1?&blank:&r;
        const PeDriveInput *f=i==2?NULL:&good;
        const PeWindowState *window=i==3?NULL:&w;
        PeDriveOutput *out=i==4?NULL:&o;
        CHECK(pe_rte_begin(target,f,window,out,&prepared)==PE_INVALID);
        CHECK(pe_rte_fast_step(target,f,window,out)==PE_INVALID);
        CHECK(!r.calls && r.pwm.inhibited && !o.faults);
    }
    pe_rte_inhibit(NULL,&o,PE_F_TRIP,0);
    pe_rte_inhibit(&r,NULL,PE_F_TRIP,0);
    CHECK(!r.drive.latched && !o.faults);
    for (int k=0;k<11;++k) {
        PeDriveInput in=good;
        switch (k) {
        case 0: in.adc.version=1; break;
        case 1: in.position_valid=false; break;
        case 2: in.mechanical=-0.1f; break;
        case 3: in.mechanical=PE_TAU_F; break;
        case 4: case 5: in.Dc_Bus_Volt_Meas[k-4]=NAN; break;
        case 6: in.identity[5]=0; break;
        case 7: in.phase.x[3]=NAN; break;
        case 8: in.time.position_us-=c.period_us; break;
        default: in.time.sample_us[k-9]-=c.period_us; break;
        }
        CHECK(step(&r,in,&o)==PE_WAIT && !r.acquired && !r.calls && !o.faults);
    }
    /* 首帧前的低电平资格与新序复位，逐项只破坏一个外部前提。 */
    for (int k=0;k<12;++k) {
        PeDriveRte x=r;
        PeDriveInput in=good;
        if (!k) in.service_released=false;
        else in.trip_mask=1;
        CHECK(step(&x,in,&o)==PE_REJECTED && x.drive.latched);
        in=frame(&x,1);
        if (k==1) in.present=false;
        if (k==2) in.command.valid=false;
        if (k==3) in.command.owner=0;
        if (k==4) in.command.enable=true;
        if (k==5) in.command.time_us-=c.command_us;
        if (k!=7) CHECK(step(&x,in,&o)==PE_REJECTED);
        CHECK(x.drive.edges.low_reset==(k>=6 && k!=7));
        in=frame(&x,2);
        in.command.reset=true; in.reset_authorized=k!=6;
        if (k==8) in.command.owner++;
        if (k==9) in.command.sequence=1;
        if (k==10) in.command.sequence=0x80000001U;
        CHECK(step(&x,in,&o)==(k==11?PE_WAIT:PE_REJECTED));
        CHECK(!x.calls && !x.drive.edges.low_reset && (x.drive.latched!=0)==(k!=11));
    }
    CHECK(step(&r,good,&o)==PE_OK);
    for (int i=0;i<3;++i) {
        PeDriveRte x=r;
        PeDriveInput in=frame(&x,1);
        in.time.load_us=in.now_us+(i?c.prediction_us+1:0);
        if (i==2) in.trip_mask=1;
        CHECK(step(&x,in,&o)==PE_REJECTED && x.calls==1 && x.pwm.inhibited);
        CHECK(o.faults==(i==2?PE_F_TRIP:0));
    }
    good.trip_mask=1;
    CHECK(step(&r,good,&o)==PE_DUPLICATE && o.faults==PE_F_TRIP && r.calls==1);
    return 0;
}

static int feedback_edges(void)
{
    PeDriveRte r;
    PeDriveOutput o;
    CHECK(!startup(&r,&o,1));
    PeDrive missing={.param={.valid=true}};
    CHECK(!CtrlSw_ParamValid(&missing,&r.active));
    PeDriveInput good=frame(&r,4);
    CHECK(CtrlSw_Exec(&r.drive,NULL,&good,false,&o)==PE_INVALID);
    const uint32_t cause[]={PE_F_FRAME|PE_F_BUS|PE_F_SENSOR,PE_F_SERVICE,PE_F_FRAME|PE_F_BUS|PE_F_SENSOR|PE_F_MOTION,
        PE_F_BUS,PE_F_SENSOR,PE_F_SENSOR,PE_F_SPEED};
    for (int j=0;j<7;++j) {
        PeDrive s=r.drive;
        PeDriveInput in=good;
        if (j==0) { in.adc.version=1; in.adc.offsets_ready=true; }
        if (j==1) in.service_released=false;
        if (j==2) in.present=false;
        if (j==3) in.Dc_Bus_Volt_Meas[1]=NAN;
        if (j==4) in.valid_mask=127;
        if (j==5) in.phase.x[3]=INFINITY;
        if (j==6) in.mechanical=0.099f;
        CtrlSw_Check(&s,&r.active,&in,&o);
        CHECK(o.faults==cause[j]);
        if (j==5) CHECK(s.bad_phase==8);
    }
    PeDriveConfig cfg=ProductConfig_Default();
    CHECK(pe_drive_init(&r,&cfg,1,0,1)==PE_OK);
    for (uint32_t k=0;k<5;++k) {
        PeDriveInput in=frame(&r,k);
        in.offsets_ok=k==3;
        in.command.enable=false;
        CHECK(CtrlSw_Exec(&r.drive,&r.active,&in,false,&o)==PE_OK && !o.faults);
        CHECK(o.mode==(k==0 ? PE_INIT : k<3 ? PE_CALIB : PE_STANDBY));
    }
    /* 绑定原始采集版本后，运行、预充及待机都不能再接受未校零的反馈。 */
    const PeDriveMode mode[]={PE_RUN,PE_BOOTSTRAP,PE_STANDBY};
    for (int j=0;j<3;++j) {
        cfg.bootstrap=j==1;
        CHECK(pe_drive_init(&r,&cfg,1,0,1)==PE_OK);
        r.drive.adc_version=1;
        for (uint32_t k=0;k<=4;++k) {
            PeDriveInput in=frame(&r,k);
            in.command.enable=j!=2 && k>=3;
            in.adc=(PeAdcQuality){.instance=1,.version=1,.event=k,.sample=k,.time_us=in.now_us,
                .received=255,.recovery=255,.offsets_ready=k<4};
            CHECK(CtrlSw_Exec(&r.drive,&r.active,&in,false,&o)==PE_OK);
            if (k==3) CHECK(o.mode==mode[j] && !o.faults);
        }
        CHECK(o.faults==PE_F_CONFIG && !o.request.valid);
    }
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
        if (k==7) {
            for (int i=0;i<3;++i) {
                PeDriveRte copy=r;
                PeDriveInput reset=in;
                reset.command.reset=reset.reset_authorized=true;
                if (!i) reset.command.enable=true;
                if (i==1) reset.inhibited=false;
                if (i==2) reset.command.owner=0;
                CHECK(step(&copy,reset,&o)==PE_OK && o.mode==PE_FAILURE && (o.faults&PE_F_TRIP));
            }
        }
        in.command.reset = k==7;
        in.reset_authorized = true;
        CHECK(step(&r,in,&o)==PE_OK && !o.request.valid);
    }
    CHECK(o.mode==PE_INIT && !r.drive.latched && r.drive.first_cause==PE_F_TRIP);
    CHECK(step(&r,frame(&r,8),&o)==PE_OK && !o.request.valid);
    CHECK(!admission_edges());
    CHECK(!feedback_edges());
    return 0;
}


static int command_edges_test(void)
{
    PeDriveConfig cfg=ProductConfig_Default();
    PeDriveRte r;
    PeDriveOutput o;
    CHECK(pe_drive_init(&r,&cfg,1,0,1)==PE_OK);
    for (uint32_t k=0;k<3;++k) {
        PeDriveInput in=frame(&r,k);
        if (k) {
            PeDriveRte blocked=r;
            in.inhibited=false;
            CHECK(step(&blocked,in,&o)==PE_OK && o.mode==r.drive.mode && !o.faults);
        }
        CHECK(step(&r,frame(&r,k),&o)==PE_OK && !o.faults);
    }
    PeDriveInput launch=frame(&r,3);
    launch.command.source=PE_DIRECT;
    launch.command.direct_authorized=true;
    launch.command.direct=(PeDq){-1,0};
    for (int j=0;j<10;++j) {
        PeDriveRte a=r;
        PeDriveInput in=launch;
        if (j==1) in.command.direct=(PeDq){0,1};
        if (j==2) in.command.direct.d=0;
        if (j==3) in.command.direct_authorized=false;
        if (j==4) in.command.direct.d=NAN;
        if (j==5) in.command.direct.q=NAN;
        if (j==6) in.command.source=(PeSource)99;
        if (j==7) in.command.reset=true;
        if (j==8) in.inhibited=false;
        if (j==9) in.command.owner=0;
        CHECK(step(&a,in,&o)==PE_OK && !o.faults);
        CHECK(o.mode==(j<2 ? PE_RUN : PE_STANDBY) && o.command.valid==(j<2));
    }
    CHECK(step(&r,launch,&o)==PE_OK && o.mode==PE_RUN);
    /* 时间戳和序号相同，逐字段检查重发内容。半周序号差单独检查。 */
    for (int j=0;j<10;++j) {
        PeDriveRte a=r;
        PeDriveInput in=frame(&a,4);
        in.command=launch.command;
        if (j==1) in.command.enable=false;
        if (j==2) in.command.reset=true;
        if (j==3) in.command.source=PE_TORQUE;
        if (j==4) in.command.torque.low=-2;
        if (j==5) in.command.torque.high=2;
        if (j==6) in.command.direct_authorized=false;
        if (j==7) in.command.direct.d=0;
        if (j==8) in.command.direct.q=1;
        if (j==9) in.command.sequence+=UINT32_C(0x80000000);
        CHECK(step(&a,in,&o)==PE_OK && o.request.valid==(j==0));
        CHECK(o.faults==(!j ? 0 : j==6 ? (PE_F_LINK|PE_F_COMMAND) : PE_F_LINK));
    }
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
    CHECK(!pe_command_pair(0,0,true,NULL));
    for (int i=0;i<8;++i) {
        PeDriveCommand cmd=frame(&r,11).command;
        if (i==0) cmd.valid=false;
        if (i==2) cmd.source=PE_SPEED;
        if (i==3) cmd.source=PE_DIRECT;
        if (i==4) cmd.target=NAN;
        if (i==5) cmd.torque.high=-1;
        if (i==6) cmd.torque=(PeRange){0,0};
        CHECK(pe_command_pair(i==6?3:0,i==1?1:i==7?3:0,true,&cmd)==(i==2 || i==7));
        CHECK(!cmd.enable && cmd.reset==(i==7));
    }
    CHECK(!command_edges_test());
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
    for (int i=0;i<6;++i) {
        const uint16_t bit=(uint16_t)(1U<<i);
        const float values[] = {nextafterf(c.release,0),c.release,nextafterf(c.sustained,0),
                                c.sustained,nextafterf(c.instant,0),c.instant};
        for (int n=0;n<6;++n) {
            PeDrive s;
            CHECK(CtrlSw_Init(&s,1,&r.active)==PE_OK);
            s.mode=PE_STANDBY;
            for (uint32_t k=0;k<3;++k) {
                in=frame(&r,k);
                in.phase.x[i]=values[n];
                CtrlSw_Check(&s,&r.active,&in,&out);
                const bool trip=n==5 || (n>=3 && k==2);
                CHECK(s.over_phase==(trip ? bit : 0) && s.phase[i].confirmed==trip);
                CHECK(s.phase[i].release_ok==(n==0 && k==2));
            }
        }
        PeDrive missing;
        CHECK(CtrlSw_Init(&missing,1,&r.active)==PE_OK);
        in=frame(&r,0);
        in.valid_mask^=bit;
        CHECK(!CtrlSw_Check(&missing,&r.active,&in,&out) && out.faults==PE_F_SENSOR);
        CHECK(missing.bad_phase==bit && !missing.phase[i].release_ok);
    }
    /* 环绕计时后稳定健康，再经历回差、失效、瞬时动作和恢复。 */
    PeConfirm ref[10]={0};
    PeDrive s;
    CHECK(CtrlSw_Init(&s,1,&r.active)==PE_OK);
    s.mode=PE_STANDBY;
    for (uint32_t k=0; k<30; ++k) {
        in=frame(&r,k);
        in.time.sample_us[0]=in.time.sample_us[1]=k*100U-150U;
        if (k==6) in.valid_mask=62;
        if (k==7) in.bus_mask=1;
        if (k==8) in.phase.x[1]=c.release;
        if (k==9) in.phase.x[2]=c.instant;
        if (k>=10 && k<13) in.phase.x[3]=-c.sustained;
        if (k==13) in.Dc_Bus_Volt_Meas[0]=25;
        if (k==14) in.Dc_Bus_Volt_Meas[1]=60;
        CtrlSw_Check(&s,&r.active,&in,&out);
        for (int i=0;i<10;++i) {
            const bool phase=i<6;
            const int j=phase ? i/3 : (i-6)/2;
            const bool valid=phase ? (in.valid_mask & (1U<<i)) : (in.bus_mask & (1U<<j));
            const float x=phase ? fabsf(in.phase.x[i]) : in.Dc_Bus_Volt_Meas[j];
            const bool trip=phase ? x>=c.sustained : (i%2 ? x>=60 : x<=25);
            PeEvidence e={.kind=valid ? PE_NEW : PE_BREAK,.tick=in.time.sample_us[j],
                .trip=valid && trip,.healthy=valid && (phase ? x<c.release : !trip),
                .detect=true,.recover=true,.force_trip=valid && phase && x>=c.instant};
            CHECK(pe_fault_confirm(&ref[i],e,phase ? c.on_us : 0,phase ? c.off_us : 0)==valid);
            const PeConfirm *actual=phase ? &s.phase[i] : (i%2 ? &s.bus[j].over : &s.bus[j].under);
            CHECK(actual->timer==ref[i].timer && actual->start==ref[i].start);
            CHECK(actual->confirmed==ref[i].confirmed && actual->release_ok==ref[i].release_ok);
        }
    }
    return 0;
}

/* 拍初、候选与清零值互异。四个桥掩码逐一判定提交或保持。 */
static int commit_paths(void)
{
    const PeDriveInput in={.time={.load_id=41,.clock=7}};
    const PeAxes old={{1,2,3,4}}, next={{-1,-2,-3,-4}};
    for (int k=0;k<7;++k) {
        PeCurrentState state={.previous=true,.integral=old};
        PeDriveOutput out={0};
        out.loop_called=k<4;
        out.modulation.limiting=k<4 ? (uint16_t)k : 0;
        out.modulation.duty=(PePhases){{0.2f,0.3f,0.4f,0.5f,0.6f,0.7f}};
        out.control.next=next;
        if (k==5) out.faults=PE_F_COMMAND;
        CurCtrl_Commit(&state,&in,k==6 ? PE_GATE_OFF : PE_GATE_PWM,&out);
        CHECK(state.previous==(k<5) && out.request.valid==(k<4) && out.request.permit==(k<4));
        CHECK(out.limited==(k>0 && k<4));
        for (int j=0;j<4;++j)
            CHECK(state.integral.x[j]==(k==0 ? next.x[j] : k<4 ? old.x[j] : 0));
        if (k<4) {
            CHECK(out.request.gate==PE_GATE_PWM && out.request.load_id==41 && out.request.clock==7);
            for (int j=0;j<6;++j) CHECK(out.request.duty.x[j]==out.modulation.duty.x[j]);
        }
    }
    return 0;
}

static int electrical(void)
{
    CHECK(!commit_paths());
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
    PeDriveRte a;
    /* 在真实发布点对照独立电机和整拍的给定与六相请求。 */
    PeDriveInput good = frame(&r,4);
    PeDriveOutput generated = {0};
    generated.motion.ready=true;
    PeDrive unit=r.drive;
    MtrCtrl_Exec(&unit,&r.active,&good,false,0,&generated);
    CHECK(generated.loop_called && generated.request.valid && generated.command.valid && !generated.faults);
    PeDriveRte normal=r;
    CHECK(step(&normal,good,&o)==PE_OK && !o.faults && o.loop_called && o.request.permit);
    CHECK(o.command.valid && o.command.instance==good.instance && o.command.event==good.event);
    CHECK(o.command.version==good.version && good.version==r.active.version);
    CHECK(generated.command.instance==good.instance && generated.command.version==good.version);
    CHECK(generated.command.event==good.event && generated.request.permit && o.request.valid);
    for (int j=0;j<PE_AXES;++j) {
        CHECK(isfinite(o.command.point.current.x[j]));
        CHECK(o.command.point.current.x[j]==generated.command.point.current.x[j]);
    }
    CHECK(!memcmp(&generated.request.duty,&o.request.duty,sizeof o.request.duty));
    CHECK(step(&normal,good,&o)==PE_DUPLICATE && !o.loop_called && !o.request.valid);
    CHECK(normal.calls==r.calls+1 && !normal.pwm.inhibited);
    CHECK(NEAR(normal.drive.control.current.integral.x[1],0.2));
    /* 只在外部帧注入错误。命令链路失效与载荷错误分别归因。 */
    for (int j=0;j<4;++j) {
        PeDriveRte bad=r;
        PeDriveInput v=good;
        if (j==0) ++v.instance;
        if (j==1) ++v.version;
        if (j==2) v.command.valid=false;
        if (j==3) v.command.target=NAN;
        CHECK(step(&bad,v,&o)==PE_OK);
        CHECK(o.faults==(j==2 ? PE_F_LINK : PE_F_COMMAND) && bad.drive.first_cause==o.faults);
        CHECK(!o.command.valid && !o.loop_called && !o.request.valid && !o.request.permit);
        CHECK(!bad.drive.control.current.previous && bad.pwm.inhibited);
    }
    for (int j=0;j<4;++j) {
        PeDrive s=r.drive;
        PeDriveInput v=good;
        s.adc_version=1;
        v.adc=(PeAdcQuality){.instance=v.instance,.version=1,.event=v.event,
            .sample=v.sample,.time_us=v.time.sample_us[0],.received=255,.offsets_ready=true};
        if (!j) v.valid_mask=0x13f;
        else {
            v.bus_mask=7;
            v.adc.bus_failed=4;
            if (j==2) v.command.enable=false;
            if (j==3) v.trip_mask=1;
        }
        const uint32_t expected[]={PE_F_SENSOR,PE_F_BUS|PE_F_COMMAND,PE_F_BUS,PE_F_BUS|PE_F_TRIP};
        CHECK(CtrlSw_Exec(&s,&r.active,&v,false,&o)==PE_OK);
        CHECK(o.faults==expected[j] && s.first_cause==expected[j]);
        CHECK(!o.loop_called && !o.request.valid);
    }
    /* 单元的坏掩码与外来未就绪运动量不能借用整拍保证。 */
    unit=r.drive;
    good.bus_mask=7;
    MtrCtrl_Command(&unit,&r.active,&good,PE_GATE_PWM,&generated);
    CHECK(generated.faults==PE_F_COMMAND && !generated.command.valid && !generated.command.event);
    MtrCtrl_Exec(&unit,&r.active,&good,false,0,&generated);
    CHECK(generated.faults==(PE_F_BUS|PE_F_COMMAND) && !generated.request.valid);
    good=frame(&r,4);
    unit=r.drive;
    unit.motion=(PeMotionState){0};
    CHECK(CtrlSw_Exec(&unit,&r.active,&good,false,&o)==PE_OK && o.faults==PE_F_COMMAND);
    unit=r.drive;
    unit.motion=(PeMotionState){0};
    unit.control.published=false;
    unit.source=good.command.source=PE_SPEED;
    CHECK(CtrlSw_Exec(&unit,&r.active,&good,false,&o)==PE_OK && !o.faults && o.waiting);
    CHECK(!o.request.valid && !unit.control.current.previous);
    PeDriveConfig c = ProductConfig_Default();
    c.kp.x[1] = NAN;
    CHECK(pe_drive_init(&a,&c,1,0,1)==PE_INVALID && (a.drive.latched&PE_F_CONFIG));
    /* 合法有限增益与 2 A 误差的乘积溢出。 */
    c.kp.x[1] = FLT_MAX;
    CHECK(pe_drive_init(&a,&c,1,0,1)==PE_OK);
    for (uint32_t k=0;k<4;++k) CHECK(step(&a,frame(&a,k),&o)==PE_OK && !o.faults);
    CHECK(step(&a,frame(&a,4),&o)==PE_OK && o.faults==PE_F_CONTROL && !o.request.valid);
    CHECK(o.loop_called && o.mode==PE_FAILURE && a.drive.mode==PE_FAILURE);
    CHECK(!a.drive.control.published && !a.drive.control.current.previous && !o.command.valid && !a.drive.edges.low_reset);
    for (int i=0;i<4;++i) CHECK(a.drive.control.current.integral.x[i]==0);
    /* 受限桥收窄到 20% 占空跨度。小给定先建立积分，再连续两拍饱和。 */
    for (unsigned mask=1; mask<=3; ++mask) {
        c=ProductConfig_Default();
        c.kp.x[1]=4;
        for (int j=0;j<2;++j)
            if (mask&(1U<<j)) c.bridge[j].duty=(PeRange){0.4f,0.6f};
        CHECK(pe_drive_init(&a,&c,1,0,1)==PE_OK);
        for (uint32_t k=0;k<=4;++k) {
            PeDriveInput v=frame(&a,k);
            v.command.target=0.3f;
            if (k==4) {
                v.phase.x[0]=0.12f;
                v.phase.x[1]=-0.02f;
                v.phase.x[2]=-0.10f;
            }
            CHECK(step(&a,v,&o)==PE_OK && !o.faults && !o.modulation.limiting);
        }
        PeAxes old=a.drive.control.current.integral;
        for (int j=0;j<4;++j) CHECK(old.x[j]!=0);
        for (uint32_t k=5;k<=6;++k) {
            CHECK(step(&a,frame(&a,k),&o)==PE_OK && !o.faults && o.loop_called);
            CHECK(o.request.valid && o.limited && o.modulation.limiting==mask);
            CHECK(!memcmp(&old,&a.drive.control.current.integral,sizeof old));
            CHECK(NEAR(o.control.next.x[1],old.x[1]+0.2));
            for (int j=0;j<2;++j) CHECK((o.modulation.scale[j]<1)==!!(mask&(1U<<j)));
        }
        PeDriveInput v=frame(&a,7);
        v.command.target=0.3f;
        CHECK(step(&a,v,&o)==PE_OK && !o.faults && o.request.valid && !o.modulation.limiting);
        CHECK(NEAR(a.drive.control.current.integral.x[1],old.x[1]+0.05));
        CHECK(!memcmp(&o.control.next,&a.drive.control.current.integral,sizeof old));
    }
    return 0;
}

/* 真实角度序列使拍初、拍末、旧给定三者可区分。分别验证短停和位置故障重启。 */
static int moving_start(float sign, bool fault)
{
    PeDriveConfig c=ProductConfig_Default();
    PeDriveRte r;
    PeDriveOutput o;
    CHECK(pe_drive_init(&r,&c,1,0,1)==PE_OK);
    float angle=2, first=0;
    for (uint32_t k=0;k<=30;++k) {
        PeDriveInput in=frame(&r,k);
        angle+=sign*(k<9 ? 0.0062831853f : k<20 ? 0.004f : 0.002f);
        in.mechanical=angle;
        in.command.source=PE_SPEED;
        in.command.target=(k<20 ? sign : -sign)*1000;
        in.command.enable=k>=3 && (k<20 || k>=(fault ? 25U : 21U));
        if (fault) {
            in.position_valid=k!=20;
            in.command.reset=in.reset_authorized=k==22;
        }
        const float old=r.drive.motion.rpm.value;
        CHECK(step(&r,in,&o)==PE_OK);
        const PeSpeed *v=&r.drive.control.speed;
        CHECK(o.speed_called==(k==9 || k==19 || k==29));
        if (o.speed_called) CHECK(o.speed_feedback==old && o.request.valid && !o.faults);
        if (k==9) {
            CHECK(fabsf(old-sign*600)<0.1f && fabsf(o.motion.rpm-old)>50);
            first=old+sign*10;
            CHECK(v->ramp==first && NEAR(v->integral,sign*0.01f));
        } else if (k<9 || (k>=20 && k<29)) {
            CHECK(!v->valid && !v->ramp && !v->integral && !r.drive.control.published);
            CHECK(!o.command.valid && !o.request.valid);
            if (k==20 && fault) CHECK(o.mode==PE_FAILURE && (o.faults&PE_F_MOTION));
        } else if (k<19) CHECK(v->ramp==first && v->event==9);
        else if (k==19) CHECK(v->ramp==first+sign*10 && fabsf(old-first)>100);
        else if (k==29) {
            CHECK(fabsf(old)>100 && fabsf(old-first)>250 && v->ramp==old-sign*10);
            CHECK(NEAR(v->integral,-sign*0.01f));
        } else CHECK(v->valid && v->event==29 && o.request.valid);
    }
    return 0;
}

static int speed(void)
{
    PeDriveRte r;
    PeDriveOutput o;
    PeDriveConfig c = ProductConfig_Default();
    CHECK(!moving_start(1,false) && !moving_start(-1,false));
    CHECK(!moving_start(1,true) && !moving_start(-1,true));
    c.speed_rate = 200000;
    c.torque_rate = 10000;
    CHECK(pe_drive_init(&r,&c,1,0,1)==PE_OK);
    PeDriveInput in = frame(&r,0);
    PeSpeed s = {0};
    in.command.target = 120;
    CHECK(SpdCtrl_Exec(&s,&r.active,&in,c.search.torque,100) && NEAR(s.torque,1));
    CHECK(NEAR(s.integral,0.02) && s.ramp==120);
    CHECK(SpdCtrl_Exec(&s,&r.active,&in,(PeRange){0,0},100));
    CHECK(s.torque==0 && s.limited && NEAR(s.integral,0.02));
    CHECK(!SpdCtrl_Exec(&s,&r.active,&in,c.search.torque,NAN) && s.ramp==120);
    s.torque_ramp = 6;
    float torque;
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

    /* 充电总超时、取消后退出超时、错号及缺少禁止确认。 */
    for (int j=0;j<4;++j) {
        CHECK(pe_drive_init(&r,&c,1,0,1)==PE_OK);
        const uint32_t last=j==0 ? 19 : j==1 ? 7 : 6;
        for (uint32_t k=0;k<=last;++k) {
            PeDriveInput in=frame(&r,k);
            in.bootstrap_id=(!j || (k==5 && j==2)) ? 2 : 3;
            in.command.enable=k==3 || (!j && k>3);
            if (j>=2 && k>=5) in.exited_mask=3;
            if (k==5 && j==3) in.inhibited=false;
            CHECK(step(&r,in,&o)==PE_OK && !o.request.valid);
            if (k>=3 && k<last) CHECK(o.mode==PE_BOOTSTRAP && !o.faults);
        }
        CHECK(o.mode==(j<2 ? PE_FAILURE : PE_STANDBY) && o.faults==(j<2 ? PE_F_TIMEOUT : 0));
    }
    return 0;
}

static int cal_edges(void)
{
    PeDriveRte r={0};
    PeDriveOutput o;
    PeDriveConfig c=ProductConfig_Default();
    const MtrId_t id=MTR_DTPPMSM_02;
    PeCalibration edit={1,2,1,true,PE_EDIT,0.25f,{{1,1,2,2}},0};
    CHECK(pe_cal_request(NULL,edit)==PE_DENIED && pe_cal_request(&r,edit)==PE_DENIED);
    CHECK(pe_motor_select(NULL,id,0,true,true)==PE_REJECTED);
    CHECK(pe_motor_select(&r,id,0,true,true)==PE_REJECTED);
    CHECK(pe_drive_init(&r,&c,1,0,1)==PE_OK);
    CHECK(pe_motor_select(&r,id,0,true,true)==PE_REJECTED);
    for (uint32_t k=0;k<3;++k) CHECK(step(&r,frame(&r,k),&o)==PE_OK);
    CHECK(pe_motor_select(&r,id,300,true,false)==PE_REJECTED);
    CHECK(pe_motor_select(&r,MTR_NONE,300,true,true)==PE_INVALID);
    for (int i=0;i<PE_AXES;++i) {
        PeDriveRte x=r;
        PeCalibration bad=edit;
        bad.kp.x[i]=-1;
        CHECK(pe_calibrate(&x,bad)==PE_DENIED && x.active.version==1);
    }
    PeCalibration rate={.instance=1,.id=3,.base=1,.authorized=true,.action=PE_SPEED_RATE,.speed_rate=5000};
    for (int i=0;i<3;++i) {
        PeDriveRte x=r;
        if (i) {
            PeDriveInput in=frame(&x,3);
            if (i==2) in.trip_mask=1;
            CHECK(step(&x,in,&o)==PE_OK && o.mode==(i==1?PE_RUN:PE_FAILURE));
        }
        CHECK(pe_calibrate(&x,rate)==PE_DENIED);
        if (i==2) CHECK(pe_motor_select(&x,id,400,true,true)==PE_REJECTED);
    }
    PeCalibration other=edit;
    other.action=(PeCalAction)99;
    CHECK(pe_calibrate(&r,other)==PE_DENIED);
    --other.id;
    CHECK(pe_cal_request(&r,other)==PE_DENIED && r.cal.id==2);
    other=edit; other.base++;
    CHECK(pe_cal_request(&r,other)==PE_DENIED);
    edit.id=3;
    CHECK(pe_calibrate(&r,edit)==PE_IDLE);
    PeCalibration apply=edit;
    apply.id++; apply.action=PE_APPLY;
    CHECK(pe_cal_request(&r,apply)==PE_QUEUED);
    for (int i=0;i<8;++i) {
        PeDriveRte x=r;
        PeDriveInput in=frame(&x,3);
        if (i<=1) {
            if (i) in.trip_mask=1;
            CHECK(step(&x,in,&o)==PE_OK);
            CHECK(pe_cal_idle(&x)==PE_DENIED && x.active.version==1);
            continue;
        }
        CHECK(pe_cal_idle(&x)==PE_READY);
        in.command.enable=false;
        if (i==2) pe_rte_inhibit(&x,&o,PE_F_TRIP,2);
        if (i==3) in.command.valid=false;
        if (i==4) in.command.owner=0;
        if (i==5) { in.event=2; in.trip_mask=1; }
        if (i==6) in.inhibited=false;
        if (i==7) in.command.enable=true;
        CHECK(step(&x,in,&o)==(i==5?PE_DUPLICATE:PE_OK));
        CHECK(x.cal.status==PE_DENIED && x.active.version==1);
        if (i==5) CHECK(x.calls==3 && o.faults==PE_F_TRIP);
        if (i==6) {
            PeCalibration retry=apply;
            ++retry.id;
            CHECK(pe_calibrate(&x,retry)==PE_DENIED && x.cal.id==retry.id);
        }
    }
    /* 两种机器的首点因子相差一个单精度间隔。 */
    c.motor=MTR_DTPPMSM_01;
    c.search.min_factor=0.5999999642372131f;
    CHECK(pe_drive_init(&r,&c,1,0,1)==PE_OK);
    for (uint32_t k=0;k<3;++k) CHECK(step(&r,frame(&r,k),&o)==PE_OK);
    CHECK(pe_motor_select(&r,id,300,true,true)==PE_INVALID && r.active.version==1);
    CHECK(r.active.config.motor==MTR_DTPPMSM_01);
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
    CHECK(staged.cal.applied_event==3 && staged.active.machine.resistance==0.3f);
    CHECK(staged.active.gains.kp.x[0]==2 && staged.counter==r.counter);
    PeDriveRte scratch = r;
    PeCalibration edit = {.instance=1,.id=3,.base=2,.authorized=true,.action=PE_DEFAULTS};
    CHECK(pe_calibrate(&scratch,edit)==PE_IDLE && scratch.cal.pending.machine.resistance==0.1f);
    CHECK(scratch.cal.pending.gains.kp.x[0]==1 && scratch.active.gains.kp.x[0]==2);
    edit.id++; edit.action=PE_DISCARD;
    CHECK(pe_calibrate(&scratch,edit)==PE_IDLE && scratch.cal.pending.machine.resistance==0.3f);
    edit.id++; edit.action=PE_SAVE;
    CHECK(pe_calibrate(&scratch,edit)==PE_UNSUPPORTED && scratch.active.version==2);
    for (int i=0;i<3;++i) {
        edit.id++; edit.action=PE_EDIT;
        edit.resistance=i==0 ? 0 : (i==1 ? -1 : NAN);
        CHECK(pe_calibrate(&scratch,edit)==PE_DENIED);
        edit.id++; edit.action=PE_APPLY;
        CHECK(pe_calibrate(&scratch,edit)==PE_DENIED && scratch.active.version==2);
    }
    /* 独立初始化的末版夹具，进入事务前已绑定，无拍中写入。 */
    PeDriveRte last;
    CHECK(pe_drive_init(&last,&c,1,0,1)==PE_OK);
    CHECK(AswParam_Build(&c,UINT32_MAX,&last.active));
    CHECK(CtrlSw_Init(&last.drive,1,&last.active)==PE_OK);
    for (uint32_t k=0;k<3;++k) CHECK(step(&last,frame(&last,k),&o)==PE_OK);
    edit.base=UINT32_MAX; edit.id++; edit.action=PE_DISCARD;
    CHECK(pe_calibrate(&last,edit)==PE_IDLE);
    edit.id++; edit.action=PE_APPLY;
    CHECK(pe_calibrate(&last,edit)==PE_DENIED && last.active.version==UINT32_MAX);
    edit.id++; edit.action=PE_SPEED_RATE; edit.speed_rate=5000;
    CHECK(pe_calibrate(&last,edit)==PE_DENIED && last.active.version==UINT32_MAX);
    CHECK(pe_motor_select(&last,MTR_DTPPMSM_02,300,true,true)==PE_REJECTED);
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
    /* 已清锁后换机，保留首因对，清本轮桥别和接管历史。 */
    for (uint32_t k=7;k<=14;++k) {
        in=frame(&r,k);
        in.command.enable=k==10;
        in.trip_mask=k==10 ? 2 : 0;
        in.command.reset=in.reset_authorized=k==12;
        CHECK(step(&r,in,&o)==PE_OK);
    }
    CHECK(r.drive.mode==PE_STANDBY && r.drive.trip_bridge==2 && r.counter && r.acquired);
    const uint32_t calls=r.calls;
    CHECK(pe_motor_select(&r,MTR_DTPPMSM_02,1500,true,true)==PE_OK);
    CHECK(!r.counter && !r.acquired && !r.speed_due && r.start_us==1500 && r.calls==calls);
    CHECK(r.drive.first_event==10 && r.drive.first_cause==PE_F_TRIP && !r.drive.trip_bridge);
    CHECK(!r.drive.motion.started && CtrlSw_ParamValid(&r.drive,&r.active));
    CHECK(r.cal.pending.version==r.active.version && r.active.version==5);
    CHECK(!cal_edges());
    return 0;
}

/* 用有效旧请求和非零诊断预填输出，检查各独立入口和提前返回。 */
static const PeDriveOutput stale = {
    .request = {.gate=PE_GATE_PWM, .valid=true, .permit=true, .duty={{1,2,3,4,5,6}}},
    .command = {.valid=true, .event=99}, .loop_called=true, .speed_called=true,
    .faults=PE_F_BUS, .limited=true, .modulation.limiting=3
};

static bool cleared(const PeDriveOutput *o)
{
    for (int i=0; i<6; ++i) if (o->request.duty.x[i]!=0) return false;
    return !o->request.valid && !o->request.permit && o->request.gate==PE_GATE_OFF &&
           !o->command.valid && !o->command.event && !o->loop_called && !o->speed_called &&
           !o->limited && !o->modulation.limiting;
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
    PeDriveRte no_ramp=r;
    no_ramp.drive.control.published=false;
    no_ramp.drive.control.speed.torque_ramp=2;
    PeDriveInput off=frame(&no_ramp,4);
    off.command.enable=false;
    CHECK(step(&no_ramp,off,&o)==PE_OK && !o.faults && o.mode==PE_STANDBY);
    CHECK(!no_ramp.drive.control.speed.torque_ramp && !o.request.permit && !o.loop_called);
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
    for (int i=0; i<PE_AXES; ++i) CHECK(r.drive.control.current.integral.x[i]==o.control.next.x[i]);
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
    in = frame(&r,6);
    in.command.enable = false;
    CHECK(step(&r,in,&o)==PE_OK && !o.faults && o.mode==PE_STANDBY);
    CHECK(!o.loop_called && !o.command.valid && !r.drive.control.current.previous && r.pwm.inhibited);
    for (int i=0;i<PE_AXES;++i) CHECK(r.drive.control.current.integral.x[i]==0);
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
        if (y.speed_called) CHECK(y.command.origin==k && y.command.torque_read==b.drive.control.speed.torque);
        CHECK(!memcmp(b.pwm.compare,solo.pwm.compare,sizeof b.pwm.compare));
        CHECK(b.calls==k+1 && b.counter==solo.counter && b.pwm.inhibited==solo.pwm.inhibited);
        for (int i=0; i<6; ++i) CHECK(y.request.duty.x[i]==expected.request.duty.x[i]);
        for (int i=0; i<PE_AXES; ++i)
            CHECK(b.drive.control.current.integral.x[i]==solo.drive.control.current.integral.x[i]);
    }
    return 0;
}

/* 每次从同一有效组出发，失败时保留原先发布的派生组。 */
static int config_edges(void)
{
    PeDriveConfig cfg=ProductConfig_Default();
    PeDriveParam active;
    PeDriveRte rte;
    CHECK(AswParam_Build(&cfg,7,&active));
    CHECK(!AswParam_Build(NULL,8,&active) && !AswParam_Build(&cfg,8,NULL));
    CHECK(!AswParam_Build(&cfg,0,&active) && active.version==7);
    CHECK(pe_drive_init(NULL,&cfg,1,0,1)==PE_INVALID);
    CHECK(pe_drive_init(&rte,&cfg,1,0,0)==PE_INVALID && !rte.initialized && rte.pwm.inhibited);
    const MtrParam_t *first=MtrParam_Find(MTR_DTPPMSM_01);
    PeMachine saved=active.machine;
    CHECK(!MtrParam_Convert(first,NULL));
    for (int i=0;i<11;++i) {
        MtrParam_t m=*first;
        switch (i) {
        case 0: m.version=0; break;
        case 1: m.name=NULL; break;
        case 2: m.id=MTR_NONE; break;
        case 3: m.shift=0; break;
        case 4: m.inertia=NAN; break;
        case 5: m.inertia=0; break;
        case 6: m.basis=(MtrBasis_t)9; break;
        case 7: m.self_d=1; break;
        case 8: m.self_q=1; break;
        case 9: m.mutual_d=1; break;
        default: m=*MtrParam_Find(MTR_DTPPMSM_02); m.self_d=m.mutual_d; break;
        }
        CHECK(!MtrParam_Convert(&m,&saved) && saved.pairs==active.machine.pairs);
    }
    for (int n=0;n<33;++n) {
        PeDriveConfig bad=cfg;
        switch (n) {
        case 0: bad.timeout_us=bad.period_us; break;
        case 1: bad.speed_div=0; break;
        case 2: bad.startup_timeout_us=bad.period_us; break;
        case 3: bad.speed_phase=bad.speed_div; break;
        case 4: bad.command_us=bad.period_us*bad.speed_div-1; break;
        case 5: bad.prediction_us=0; break;
        case 6: bad.skew_us=bad.prediction_us+1; break;
        case 7: bad.zero=129*PE_TAU_F; break;
        case 8: bad.max_step=0; break;
        case 9: bad.max_step=PE_PI_F; break;
        case 10: bad.speed_rate=0; break;
        case 11: bad.rpm_max=0; break;
        case 12: bad.voltage_max=0; break;
        case 13: case 14: bad.speed_kp=n==13?NAN:-1; break;
        case 15: case 16: bad.speed_ki=n==15?NAN:-1; break;
        case 17: case 18: bad.torque_rate=n==17?NAN:-1; break;
        case 19: bad.release=0; break;
        case 20: bad.release=bad.sustained; break;
        case 21: bad.instant=bad.sustained; break;
        case 22: bad.instant=INFINITY; break;
        case 23: bad.bootstrap=true; bad.charge_us=0; break;
        case 24: bad.bootstrap=true; bad.exit_us=0; break;
        case 25: bad.bootstrap=true; bad.charge_us=bad.total_us; break;
        case 26: bad.bridge[0].peak=bad.sustained; break;
        case 27: bad.bridge[1].peak=2e18f; bad.sustained=3e18f; bad.instant=4e18f; break;
        case 28: bad.search.min_factor=0.7f; break;
        case 29: bad.speed_tau=FLT_MAX; break;
        case 30: case 31: case 32:
            bad.period_us=2000000; bad.command_us=20000000; bad.timeout_us=3000000;
            if (n==30) bad.speed_ki=FLT_MAX;
            if (n==31) bad.torque_rate=FLT_MAX;
            if (n==32) bad.ki.x[1]=FLT_MAX;
            break;
        }
        CHECK(!AswParam_Build(&bad,8,&active) && active.version==7 && active.derived_version==7);
    }
    for (int i=0;i<PE_AXES;++i) {
        PeDriveConfig bad=cfg;
        bad.kp.x[i]=-1;
        CHECK(!AswParam_Build(&bad,8,&active));
        bad=cfg; bad.ki.x[i]=-1;
        CHECK(!AswParam_Build(&bad,8,&active) && active.version==7);
    }
    cfg.bridge[0].peak=2; cfg.period_us=1;
    CHECK(AswParam_Build(&cfg,9,&active) && active.sample_s==0 && active.base.peak==2);
    return 0;
}
static int qualification(void)
{
    PeDriveConfig c = ProductConfig_Default();
    PeDriveRte r;
    PeDriveOutput o;
    PeDriveParam p;
    CHECK(AswParam_Build(&c,7,&p) && p.derived_version==7);
    /* 两种参数基准的映射及拒绝混填。 */
    CHECK(!MtrParam_Find(MTR_NONE));
    const MtrParam_t *second=MtrParam_Find(MTR_DTPPMSM_02);
    PeMachine m;
    CHECK(second && MtrParam_Convert(second,&m) && m.pairs==5);
    const double modal[4]={0.0025,0.004,0.0015,0.002};
    for (int i=0;i<4;++i) CHECK(NEAR(m.inductance.x[i],modal[i]));
    MtrParam_t mixed=*second;
    mixed.modal.x[3]=1;
    CHECK(!MtrParam_Convert(&mixed,&m) && NEAR(m.inductance.x[3],0.002));
    mixed=*MtrParam_Find(MTR_DTPPMSM_01);
    mixed.mutual_q=0.002f;
    CHECK(!MtrParam_Convert(&mixed,&m) && m.pairs==5);
    CHECK(NEAR(p.base.first_factor,0.6) && p.base.peak==3);
    CHECK(p.base.duty[1].mid==0.5f && p.base.duty[0].width==c.bridge[0].duty.high-c.bridge[0].duty.low);
    PeDriveConfig odd=c;
    odd.period_us=101;
    PeDriveParam offsets;
    CHECK(AswParam_Build(&odd,1,&offsets));
    CHECK(offsets.sample_s==-50*1e-6f && offsets.center_s==151*1e-6f);
    CHECK(fabsf(p.alpha-0.39346934f)<1e-6f);
    c.speed_tau=100e-6f/18.0f;
    CHECK(AswParam_Build(&c,7,&p) && p.alpha==1.0f);
    c.speed_tau=1e-6f;
    CHECK(AswParam_Build(&c,7,&p) && p.alpha==1.0f);
    c.speed_tau=0;
    CHECK(!AswParam_Build(&c,8,&p) && p.version==7);
    /* 9 V 乘单精度根号三倒数。静态构建不依赖实测，运行时扣除预留后须严格为正。 */
    c=ProductConfig_Default();
    const float volts[2]={48,9};
    c.bridge[1].duty=(PeRange){0,1};
    c.bridge[1].reserve=5.1961522102355957f;
    PePoint point;
    CHECK(AswParam_Build(&c,8,&p) && p.version==8);
    CHECK(!pe_current_command(&p.machine,&c.search,c.bridge,volts,0,0,0,NULL,&point));
    c.bridge[1].reserve=nextafterf(c.bridge[1].reserve,0.0f);
    CHECK(AswParam_Build(&c,7,&p));
    CHECK(pe_current_command(&p.machine,&c.search,c.bridge,volts,0,0,0,NULL,&point));
    c=ProductConfig_Default();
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
    c = ProductConfig_Default();
    CHECK(pe_drive_init(&r,&c,0,0,1)==PE_INVALID && !r.initialized);
    CHECK(r.pwm.inhibited && r.drive.latched==PE_F_CONFIG);
    CHECK(!startup(&r,&o,1));
    CHECK(step(&r,frame(&r,4),&o)==PE_OK && !r.pwm.inhibited);
    CHECK(!CtrlSw_ParamValid(NULL,&p) && !CtrlSw_ParamValid(&r.drive,NULL));
    CHECK(CtrlSw_Init(NULL,1,&p)==PE_INVALID);
    /* 独立初始化失败时旧许可不可继续使用。 */
    for (int k=0;k<4;++k) {
        PeDrive copy=r.drive;
        PeDriveParam arg=r.active;
        if (k==2) arg.version=0;
        if (k==3) ++arg.derived_version;
        CHECK(CtrlSw_Init(&copy,k==0 ? 0U : 1U,k==1 ? NULL : &arg)==PE_INVALID);
        CHECK(copy.latched==PE_F_CONFIG && !copy.param.valid && !copy.instance);
    }
    for (int n=0; n<6; ++n) {
        /* 独立入口分别接收状态与参数。保持运行实例只读。 */
        PeDrive s = r.drive;
        PeDriveParam group = r.active;
        PeDriveInput sample = frame(&r,5);
        if (n==0 || n==5) s.param.valid = false;
        if (n==1) s.param.instance++;
        if (n==2) s.param.motor = MTR_DTPPMSM_02;
        if (n==3) s.param.version++;
        if (n==4) group.derived_version++;
        if (n==5) sample.trip_mask = 1;
        CHECK(!CtrlSw_ParamValid(&s,&group));
        o = stale;
        CHECK(CtrlSw_Exec(&s,&group,&sample,false,&o)==PE_OK && o.mode==PE_FAILURE);
        CHECK(o.faults==(PE_F_CONFIG|(n==5 ? PE_F_TRIP : 0)));
        CHECK(!o.request.valid && !o.request.permit && o.request.gate==PE_GATE_OFF);
        CHECK(!s.control.current.previous && s.first_event==5 && s.first_cause==o.faults);
        sample = frame(&r,6);
        sample.command.enable = false;
        sample.command.reset = sample.reset_authorized = true;
        CHECK(CtrlSw_Exec(&s,&r.active,&sample,false,&o)==PE_OK && (o.faults&PE_F_CONFIG));
    }
    PeDriveRte other;
    CHECK(!startup(&other,&o,2));
    CHECK(CtrlSw_ParamValid(&r.drive,&other.active));
    PeDriveInput wrong = frame(&other,5);
    CHECK(step(&r,wrong,&o)==PE_OK && (o.faults&PE_F_COMMAND) && r.pwm.inhibited);
    PeDrive invalid = {0};
    CHECK(CtrlSw_Exec(&invalid,&p,&wrong,false,&o)==PE_INVALID && cleared(&o));
    PeDriveParam zero = {0};
    CHECK(CtrlSw_Exec(&r.drive,&zero,&wrong,false,&o)==PE_INVALID && cleared(&o));
    c = ProductConfig_Default();
    c.bootstrap = true;
    CHECK(pe_drive_init(&r,&c,1,0,1)==PE_OK);
    for (uint32_t k=0; k<3; ++k) CHECK(step(&r,frame(&r,k),&o)==PE_OK);
    PeDriveInput in = frame(&r,3);
    PeDrive unbound = r.drive;
    unbound.param.valid = false;
    CHECK(CtrlSw_Exec(&unbound,&r.active,&in,false,&o)==PE_OK);
    CHECK(o.faults==PE_F_CONFIG && o.mode==PE_FAILURE && o.request.gate==PE_GATE_OFF);
    CHECK(!startup(&r,&o,1));
    in = frame(&r,4);
    PeDriveInput prepared;
    PeWindowState w = pe_pc_window(&in);
    PeDriveRte fast = r;
    PeDriveOutput reference;
    CHECK(step(&fast,in,&reference)==PE_OK);
    CHECK(pe_rte_begin(&r,&in,&w,&o,&prepared)==PE_OK);
    CHECK(CtrlSw_Exec(&r.drive,&r.active,&prepared,r.speed_due,&o)==PE_OK && o.request.valid);
    CHECK(pe_rte_finish(&r,&prepared,&w,&o,PE_OK)==PE_OK);
    CHECK(!o.faults && o.request.valid && !r.pwm.inhibited && r.calls==fast.calls);
    CHECK(!memcmp(r.pwm.compare,fast.pwm.compare,sizeof r.pwm.compare));
    CHECK(!memcmp(&o.request.duty,&reference.request.duty,sizeof o.request.duty));
    CHECK(!memcmp(&r.drive.control.current.integral,&fast.drive.control.current.integral,sizeof r.drive.control.current.integral));
    /* 错配来自外部帧或窗口。中间的 ASW 请求保持只读。 */
    for (int i=0;i<9;++i) {
        PeDriveRte b = r;
        in = frame(&b,5); w = pe_pc_window(&in);
        if (i==0) in.command.valid=false;
        if (i==1) w.available_mask=31;
        if (i==2) in.command.enable=false;
        if (i==3) ++in.instance;
        if (i==4) ++w.clock;
        if (i==5) in.event=b.event;
        if (i==6) ++in.version;
        if (i==7) ++w.load_id;
        if (i==8) in.command.target=NAN;
        PeStatus status=pe_rte_begin(&b,&in,&w,&o,&prepared);
        if (i==5) {
            CHECK(status==PE_DUPLICATE && b.calls==r.calls);
            continue;
        }
        if (i==4 || i==7) {
            CHECK(status==PE_REJECTED && b.pwm.inhibited && !o.faults);
            continue;
        }
        CHECK(status==PE_OK);
        CHECK(CtrlSw_Exec(&b.drive,&b.active,&prepared,b.speed_due,&o)==PE_OK);
        CHECK(pe_rte_finish(&b,&prepared,&w,&o,PE_OK)==PE_OK && b.pwm.inhibited);
        CHECK(o.faults==(i==0 ? PE_F_LINK : i==1 || i==2 ? 0 : PE_F_COMMAND));
        CHECK(o.request.valid==(i==1));
        CHECK(!memcmp(r.pwm.compare,b.pwm.compare,sizeof r.pwm.compare));
    }
    CHECK(!config_edges());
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
    q.instance=1; q.authorized=false;
    CHECK(pe_cal_request(&r,q)==PE_DENIED);
    q.authorized=true; q.id=0;
    CHECK(pe_cal_request(&r,q)==PE_DENIED);
    q.id=1; q.base=2;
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
        CHECK(step(&r,pe_pc_frame(&r,k,k*100,test_bus,3),&o)==PE_OK && o.mode==PE_STANDBY);
        CHECK(r.active.version==1 && r.calls==k+1 && r.cal.status==PE_QUEUED);
    }
    CHECK(pe_cal_idle(&r)==PE_IDLE && r.cal.pending.gains.kp.x[3]==2);
    q.action=PE_APPLY;
    CHECK(pe_calibrate(&r,q)==PE_READY && r.active.version==1 && r.drive.param.version==1);
    CHECK(r.cal.pending.version==2 && r.cal.pending.derived_version==2);
    CHECK(pe_cal_request(&r,q)==PE_READY);
    PeCalibration conflict=q;
    conflict.action=PE_DISCARD;
    CHECK(pe_cal_request(&r,conflict)==PE_DENIED);
    --conflict.id;
    CHECK(pe_cal_request(&r,conflict)==PE_DENIED);
    CHECK(pe_motor_select(&r,MTR_DTPPMSM_02,600,true,true)==PE_REJECTED);
    CHECK(r.cal.pending.config.motor==c.motor && r.cal.pending.config.kp.x[3]==2);
    for (int i=0;i<11;++i) {
        PeDriveRte b=r;
        PeDriveInput in=pe_pc_frame(&b,6,600,test_bus,3);
        if (i>=7) {
            const int j=(i-7)%2;
            in.Dc_Bus_Volt_Meas[j]=i<9 ? c.common_flt.Dc_Bus_Under_Volt :
                                         c.common_flt.Dc_Bus_Over_Volt;
        }
        if (i==0) in.trip_mask=1;
        if (i==1) in.service_released=false;
        if (i==2) in.inhibited=false;
        if (i==3) in.command.enable=true;
        if (i==4) in.phase.x[5]=c.release;
        if (i==5) in.Dc_Bus_Volt_Meas[1]=c.common_flt.Dc_Bus_Over_Volt;
        if (i==6) in.valid_mask=31;
        CHECK(step(&b,in,&o)==PE_OK && b.cal.status==PE_DENIED);
        CHECK(b.active.version==1 && CtrlSw_ParamValid(&b.drive,&b.active) && b.pwm.inhibited);
        if (i==0) CHECK(o.faults==PE_F_TRIP && !o.request.permit);
        if (i==1) {
            CHECK(o.faults==PE_F_SERVICE);
            CHECK(step(&b,pe_pc_frame(&b,7,700,test_bus,3),&o)==PE_OK);
            PeDriveInput reset=pe_pc_frame(&b,8,800,test_bus,3);
            reset.command.reset=reset.reset_authorized=true;
            CHECK(step(&b,reset,&o)==PE_OK && o.faults==PE_F_SERVICE && b.pwm.inhibited);
        }
    }
    CHECK(step(&r,pe_pc_frame(&r,6,600,test_bus,3),&o)==PE_OK && r.cal.status==PE_APPLIED);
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
    for (int i=0;i<PE_AXES;++i) {
        PeDriveRte test=r;
        PeCalibration trial=q;
        trial.speed_rate=5000;
        trial.kp.x[i]=1;
        CHECK(pe_calibrate(&test,trial)==PE_DENIED && test.active.version==1);
    }
    const float rates[]={0,-1,NAN,INFINITY,nextafterf(c.speed_rate,INFINITY),
                         nextafterf(0,1),c.speed_rate};
    for (int j=0;j<7;++j) {
        PeDriveRte test=r;
        PeCalibration trial=q;
        trial.id++;
        trial.speed_rate=rates[j];
        CHECK(pe_calibrate(&test,trial)==(j==6 ? PE_READY : PE_DENIED));
    }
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
    pe_rte_inhibit(&after,&o,PE_F_TRIP,9);
    CHECK(after.active.version==2 && after.cal.status==PE_APPLIED && after.pwm.inhibited);
    CHECK(o.faults==PE_F_TRIP && o.mode==PE_FAILURE);
    CHECK(o.speed_called && o.command.valid && !after.drive.control.speed.valid && !after.drive.control.published);
    CHECK(step(&r,in,&o)==PE_OK && o.speed_called && o.command.origin==9);
    CHECK(r.cal.applied_event==9 && o.command.version==2 && o.request.version==2);
    CHECK(NEAR(r.drive.control.speed.ramp,5) && r.calls==10 && r.active.gains.kp.x[0]==1);
    CHECK(r.active.machine.resistance==0.1f && r.active.config.speed_rate==5000);
    CHECK(r.active.speed_step==5000*r.active.speed_period);
    CHECK(step(&late,in,&o)==PE_OK && o.speed_called && NEAR(late.drive.control.speed.ramp,10));
    CHECK(pe_cal_idle(&late)==PE_READY);
    for (int i=0;i<11;++i) {
        PeDriveRte wait=late;
        PeDriveInput changed=frame(&wait,10);
        changed.command.source=PE_SPEED;
        changed.command.target=120;
        if (i==0) changed.command.source=PE_TORQUE;
        if (i==1) changed.command.enable=false;
        if (i==2) changed.command.reset=true;
        if (i==3) changed.command.time_us-=c.command_us;
        if (i==4) changed.command.owner++;
        if (i==5) changed.service_released=false;
        if (i==6) changed.valid_mask=31;
        if (i==7) changed.time.position_us-=c.period_us;
        if (i==8) changed.command.target=NAN;
        if (i==9 || i==10) changed.command.torque.low=1;
        if (i==10) changed.command.time_us-=c.command_us;
        CHECK(step(&wait,changed,&o)==PE_OK && wait.cal.status==PE_DENIED);
        CHECK(wait.active.version==1 && !o.speed_called);
        if (i==3) CHECK(o.faults==PE_F_LINK);
        if (i>=8) CHECK(o.faults==(PE_F_COMMAND | (i==10 ? PE_F_LINK : 0)) &&
                        !o.command.valid && !o.request.valid && wait.pwm.inhibited);
    }
    for (uint32_t k=10; k<=19; ++k) {
        in = frame(&late,k);
        in.command.source = PE_SPEED;
        in.command.target = 120;
        CHECK(step(&late,in,&o)==PE_OK && !o.faults && o.speed_called==(k==19));
        CHECK(late.calls==k+1 && o.request.version==(k==19 ? 2U : 1U));
    }
    CHECK(late.cal.applied_event==19 && late.cal.status==PE_APPLIED);
    CHECK(NEAR(late.drive.control.speed.ramp,15) && o.command.origin==19 && o.command.version==2);
    return 0;
}


static int command_limits(void)
{
    PeDriveRte r;
    PeDriveOutput o;
    CHECK(!startup(&r,&o,1));
    const PeMotion m=o.motion;
    const PeRange unit={-1,1}, bad={1,2};
    PeDriveInput in=frame(&r,4);
    const PeDriveParam *p=&r.active;
    PeSpeed speed={0};
    float torque=5;
    CHECK(!SpdCtrl_Exec(NULL,p,&in,unit,0) && !SpdCtrl_Exec(&speed,NULL,&in,unit,0));
    CHECK(!SpdCtrl_Exec(&speed,p,NULL,unit,0) && !SpdCtrl_Exec(&speed,p,&in,bad,0));
    in.command.target=NAN;
    CHECK(!SpdCtrl_Exec(&speed,p,&in,unit,0) && !speed.valid);
    in.command.target=1;
    CHECK(SpdCtrl_Exec(&speed,p,&in,(PeRange){-0.01f,0.01f},0));
    CHECK(speed.limited && speed.torque==0.01f && speed.ramp==1);
    CHECK(!TrqCmd_Exec(NULL,p,unit,1,&torque) && !TrqCmd_Exec(&speed,NULL,unit,1,&torque));
    CHECK(!TrqCmd_Exec(&speed,p,unit,1,NULL) && !TrqCmd_Exec(&speed,p,unit,NAN,&torque));
    CHECK(torque==5 && speed.torque_ramp==0);
    PeCurrentCommand out;
    CHECK(!CurCmdGen_Exec(p,NULL,m,&speed,&out) && !CurCmdGen_Exec(p,&in,m,NULL,&out));
    for (int j=0;j<10;++j) {
        PeDriveInput v=in;
        PeSpeed idle={0};
        if (!j) v.bus_mask=1;
        if (j==1) v.command.valid=false;
        if (j==2) v.instance=0;
        if (j==3) v.command.owner=0;
        if (j==4) ++v.version;
        if (j==5) v.command.time_us-=p->config.command_us;
        if (j==6) v.command.torque=bad;
        if (j==7) v.command.source=PE_SPEED;
        if (j==8) v.command.source=(PeSource)99;
        if (j==9) v.command.target=NAN;
        CHECK(!CurCmdGen_Exec(p,&v,m,&idle,&out) && !out.valid && !idle.torque_ramp);
    }
    PeDriveConfig cfg=ProductConfig_Default();
    PeDriveParam wide;
    cfg.torque_rate=1000;
    speed.torque_ramp=-3;
    CHECK(AswParam_Build(&cfg,1,&wide) && TrqCmd_Exec(&speed,&wide,unit,0,&torque) && torque==-1);
    cfg.period_us=1000000;
    cfg.timeout_us=5000000;
    cfg.command_us=10000000;
    cfg.rpm_max=cfg.torque_rate=FLT_MAX;
    cfg.search.torque=(PeRange){-FLT_MAX,FLT_MAX};
    CHECK(AswParam_Build(&cfg,1,&wide));
    speed.torque_ramp=1;
    CHECK(TrqCmd_Exec(&speed,&wide,(PeRange){0,0.1f},0.1f,&torque) && torque==0.1f);
    speed.torque_ramp=0x1.8p+104f;
    CHECK(!TrqCmd_Exec(&speed,&wide,(PeRange){0,FLT_MAX},FLT_MAX,&torque));
    CHECK(speed.torque_ramp==0x1.8p+104f && torque==0.1f);
    speed.ramp=speed.torque_ramp=-FLT_MAX;
    in.command.torque=cfg.search.torque;
    in.command.target=FLT_MAX;
    CHECK(!TrqCmd_Exec(&speed,&wide,in.command.torque,FLT_MAX,&torque));
    CHECK(!SpdCtrl_Exec(&speed,&wide,&in,unit,0) && speed.ramp==-FLT_MAX);
    CHECK(!CurCmdGen_Exec(&wide,&in,m,&speed,&out) && !out.valid && speed.torque_ramp==-FLT_MAX);
    return 0;
}

static int motor_limits(void)
{
    PeDriveRte r;
    PeDriveOutput o;
    CHECK(!startup(&r,&o,1));
    const PeMotion m=o.motion;
    const PeDriveParam *p=&r.active;
    /* 独立整拍尊重调用者的 40 r/min 起点，反馈 20 仅供 PI 计算。 */
    PeDrive standalone=r.drive;
    standalone.control=(PeMotorCtrlState){.speed={.ramp=40}};
    PeDriveInput first=frame(&r,4);
    first.command.source=standalone.source=PE_SPEED;
    first.command.target=80;
    o=(PeDriveOutput){.motion=m};
    MtrCtrl_Exec(&standalone,p,&first,true,20,&o);
    CHECK(!o.faults && o.speed_called && o.command.valid && standalone.control.published);
    CHECK(standalone.control.speed.ramp==50 && NEAR(standalone.control.speed.integral,0.03));
    for (int j=0;j<4;++j) {
        PeDrive unit=r.drive;
        PeDriveInput in=frame(&r,4);
        in.command.source=unit.source=PE_SPEED;
        o=(PeDriveOutput){.motion=m};
        if (j==1) in.command.torque=(PeRange){1,2};
        if (j==2) {
            PeDriveInput prev=frame(&r,3);
            prev.command.source=PE_SPEED;
            CHECK(SpdCtrl_Exec(&unit.control.speed,p,&prev,prev.command.torque,0));
            unit.control.published=false;
        }
        if (j==3) in.trip_mask=1;
        MtrCtrl_Exec(&unit,p,&in,j!=2,0,&o);
        CHECK(o.faults==(j==1 ? PE_F_COMMAND : j==3 ? PE_F_TRIP : 0));
        CHECK(o.request.valid==!(j%2) && o.speed_called==(j!=2));
        if (j==2) CHECK(!o.waiting && o.command.origin==3 && unit.control.speed.event==3);
    }
    for (int j=0;j<2;++j) {
        PeDrive unit=r.drive;
        PeDriveInput in=frame(&r,4);
        in.bus_mask=1;
        o=(PeDriveOutput){.faults=j ? 0 : PE_F_BUS,.waiting=j!=0};
        MtrCtrl_Command(&unit,p,&in,PE_GATE_PWM,&o);
        CHECK(o.faults==(j ? 0 : PE_F_BUS) && !o.command.valid);
    }
    /* 用独立入口的外部相量、旧积分及配置触发失败，保留对应阶段的输出哨兵。 */
    for (int j=0;j<5;++j) {
        PeDriveConfig cfg=ProductConfig_Default();
        PeDriveParam param;
        PeDriveInput in=frame(&r,4);
        PeDrive unit=r.drive;
        cfg.decouple=false;
        cfg.voltage_max=FLT_MAX;
        in.command.target=0;
        if (!j) in.phase.x[0]=FLT_MAX;
        if (j==1 || j==2) unit.control.current.integral.x[PE_MD]=0.75f*FLT_MAX;
        if (j==1) unit.control.current.integral.x[PE_DD]=0.75f*FLT_MAX;
        if (j==3) {
            cfg.kp.x[PE_MD]=FLT_MAX;
            in.command.source=unit.source=PE_DIRECT;
            in.command.direct_authorized=true;
            in.command.direct.d=-2;
        }
        if (j==4) {
            cfg.search.harmonic_count=1;
            cfg.search.harmonic_speed=1;
            cfg.search.harmonics[0]=(PeHarmonic){1,4,0};
            in.command.target=1.2f;
        }
        CHECK(AswParam_Build(&cfg,1,&param));
        o=(PeDriveOutput){.motion=m};
        o.control.next.x[0]=5;
        o.modulation.span[0]=7;
        MtrCtrl_Exec(&unit,&param,&in,false,0,&o);
        CHECK(o.faults==(!j ? PE_F_SENSOR : j<4 ? PE_F_CONTROL : 0));
        CHECK(o.request.valid==(j==4) && o.loop_called==(j!=0));
        if (j<4) CHECK(o.modulation.span[0]==7 && !unit.control.current.previous);
        if (j==3) CHECK(o.control.next.x[0]==5);
        if (j==4) CHECK(o.limited && o.command.point.injection_removed &&
            !o.command.point.derated && !o.command.point.current.x[PE_DD]);
    }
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
        if (i==7) in.Dc_Bus_Volt_Meas[1]=b.active.config.common_flt.Dc_Bus_Under_Volt;
        CHECK(step(&b,in,&o)==PE_OK);
        if (i<3) {
            CHECK(!o.faults && o.command.valid && o.command.point.derated && o.limited);
            CHECK(NEAR(o.command.point.estimate,i==0 ? 0.6 : i==1 ? -0.3 : 0));
        } else {
            CHECK(o.faults==(i==7 ? PE_F_UNDER : PE_F_COMMAND));
            CHECK(!o.request.valid && b.pwm.inhibited);
        }
    }
    /* 独立给定只改变实时母线。转矩常数 1.5 N·m/A，2 A 时需 2 V。 */
    PeDriveParam p=r.active;
    p.machine.pairs=2;
    p.machine.flux=0.25f;
    p.machine.resistance=1;
    p.config.search.derate=false;
    p.config.bridge[0].reserve=p.config.bridge[1].reserve=1;
    CHECK(pe_machine_valid(&p.machine) && pe_search_valid(&p.config.search));
    CHECK(p.config.search.count==1 && p.config.search.points[0]==0 &&
          3*p.machine.pairs*p.machine.flux > p.config.search.min_factor);
    PeMotion motion={.ready=true};
    PeSpeed source={0};
    PeCurrentCommand given={0};
    PeBridge saved[2];
    memcpy(saved,p.config.bridge,sizeof saved);
    for (int j=0;j<3;++j) {
        PeDriveInput v=frame(&r,4);
        v.command.target=3;
        if (j) v.Dc_Bus_Volt_Meas[j-1]=5;
        CHECK(CurCmdGen_Exec(&p,&v,motion,&source,&given)==(j==0));
        CHECK(given.valid==(j==0) && given.point.current.x[PE_MQ]==(j ? 0 : 2));
        CHECK(!memcmp(saved,p.config.bridge,sizeof saved));
    }
    /* 两个预留量分别为 1、2 V。交换母线后可用半径从 12.856 V 变为 11.856 V。 */
    p.machine.resistance=6;
    p.config.bridge[1].reserve=2;
    for (int j=0;j<2;++j) {
        PeDriveInput v=frame(&r,4);
        v.command.target=3;
        v.Dc_Bus_Volt_Meas[j]=30;
        PePoint point;
        CHECK(pe_current_command(&p.machine,&p.config.search,p.config.bridge,
                                 v.Dc_Bus_Volt_Meas,0,0,3,NULL,&point)==(j==0));
        CHECK(pe_current_command_in_range(&p.machine,&p.config.search,p.config.search.torque,
                                          p.config.bridge,v.Dc_Bus_Volt_Meas,0,0,3,NULL,&point)==(j==0));
        CHECK(CurCmdGen_Exec(&p,&v,motion,&source,&given)==(j==0));
    }
    /* 独立给定：运动量失败在斜坡写点之后。整拍故障收尾则清状态。 */
    PeDriveConfig ramp_cfg=ProductConfig_Default();
    ramp_cfg.torque_rate=10000;
    PeDriveParam ramp;
    CHECK(AswParam_Build(&ramp_cfg,r.active.version,&ramp));
    /* 独立分段调用仍由 Finish 处理速度保持和发布资格。 */
    PeDrive staged=r.drive;
    PeDriveInput request=frame(&r,4);
    PeDriveOutput ready={.motion=motion};
    MtrCtrl_Command(&staged,&ramp,&request,PE_GATE_PWM,&ready);
    MtrCtrl_Finish(&staged,PE_GATE_PWM,&ready);
    CHECK(ready.command.valid && staged.control.published && staged.control.speed.torque_ramp==1);
    PeDriveOutput off={0};
    MtrCtrl_Finish(&staged,PE_GATE_OFF,&off);
    CHECK(!off.command.valid && !staged.control.published && !staged.control.speed.torque_ramp);
    for (int j=0;j<2;++j) {
        PeDriveInput v=frame(&r,4);
        v.command.target=2;
        PeMotion bad=motion;
        if (j) bad.angle=nextafterf(128*PE_TAU_F,INFINITY);
        else bad.omega=NAN;
        PeSpeed sp={0};
        CHECK(!CurCmdGen_Exec(&ramp,&v,bad,&sp,&given) && !given.valid);
        CHECK(sp.torque_ramp==1);
        ++v.event;
        v.now_us+=100;
        CHECK(CurCmdGen_Exec(&ramp,&v,motion,&sp,&given) && sp.torque_ramp==2);
        PeDrive unit=r.drive;
        PeDriveOutput y={.motion=bad};
        MtrCtrl_Command(&unit,&ramp,&v,PE_GATE_PWM,&y);
        CHECK(y.faults==PE_F_COMMAND && !y.command.valid && unit.control.speed.torque_ramp==1);
        MtrCtrl_Finish(&unit,PE_GATE_PWM,&y);
        CHECK(unit.control.speed.torque_ramp==0);
        unit=r.drive;
        y=(PeDriveOutput){.motion=bad};
        MtrCtrl_Exec(&unit,&ramp,&v,false,0,&y);
        CHECK(y.faults==PE_F_COMMAND && unit.control.speed.torque_ramp==0);
        /* 独立速度拍仍接收外部旧速度和目标。已配置限幅不能掩盖无穷输入。 */
        unit=r.drive;
        unit.source=v.command.source=PE_SPEED;
        v.command.target=j ? INFINITY : 2;
        y=(PeDriveOutput){.motion=motion};
        MtrCtrl_Exec(&unit,&ramp,&v,true,j ? 0 : INFINITY,&y);
        CHECK(y.speed_called && y.faults==PE_F_COMMAND && !y.command.valid && !unit.control.speed.valid);
        v.command.source=PE_TORQUE;
        v.command.target=2;
        sp=(PeSpeed){0};
        bad.ready=false;
        CHECK(!CurCmdGen_Exec(&ramp,&v,bad,&sp,&given) && sp.torque_ramp==0);
        v.command.source=PE_DIRECT;
        CHECK(!CurCmdGen_Exec(&ramp,&v,motion,&sp,&given) && sp.torque_ramp==0);
    }
    /* 同一时刻只有速度保持值过期，外层命令依然新鲜。 */
    for (int j=0;j<3;++j) {
        PeDriveInput v=frame(&r,4);
        v.command.source=PE_SPEED;
        source=(PeSpeed){.valid=true,.event=2,.time_us=v.now_us-(p.config.command_us-1U+(uint32_t)j)};
        CHECK(CurCmdGen_Exec(&p,&v,motion,&source,&given)==(j==0));
        if (!j) CHECK(given.origin==2 && given.event==4);
        else CHECK(!given.valid);
        PeDriveRte held=r;
        held.drive.source=PE_SPEED;
        held.drive.control.speed=source;
        CHECK(step(&held,v,&o)==PE_OK && !o.speed_called);
        CHECK(o.faults==(j ? PE_F_COMMAND : 0) && o.command.valid==(j==0));
        held=r;
        v=frame(&held,4);
        v.command.time_us=v.now_us-(p.config.command_us-1U+(uint32_t)j);
        CHECK(step(&held,v,&o)==PE_OK && o.faults==(j ? PE_F_LINK : 0));
    }
    PeSpeed speed = {.integral=0.5f};
    PeDriveInput in = frame(&r,4);
    CHECK(SpdCtrl_Exec(&speed,&r.active,&in,(PeRange){0,0},0));
    CHECK(speed.torque==0 && speed.limited && speed.integral==0.5f);
    CHECK(!command_limits() && !motor_limits());
    return 0;
}

/* 独立量化接收外来请求。分段收尾只消费该拍 ASW 原始结果。 */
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
    const uint16_t expected[6]={5000,5361,4639,5313,5313,4688};
    for (int i=0; i<27; ++i) {
        if (i>=4 && i<9) {
            PeDriveRte b;
            PeDriveOutput other;
            CHECK(!startup(&b,&other,1));
            PeDriveInput v=frame(&b,4);
            PeWindowState window=pe_pc_window(&v);
            if (i==4) ++v.time.clock;
            if (i==5) ++v.time.load_id;
            if (i==6) v.event=b.event;
            if (i==7) ++v.version;
            if (i==8) ++v.instance;
            const PeStatus st=pe_rte_fast_step(&b,&v,&window,&other);
            CHECK(st==(i<6 ? PE_REJECTED : i==6 ? PE_DUPLICATE : PE_OK));
            CHECK(b.pwm.inhibited && other.faults==(i>6 ? PE_F_COMMAND : 0));
            continue;
        }
        PeActuation a={.valid=true,.permit=true,.gate=PE_GATE_PWM,
                       .duty={{0.5f,0.5f,0.5f,0.5f,0.5f,0.5f}}};
        if (i==0) a.valid=false;
        else if (i==1) a.permit=false;
        else if (i==2) a.gate=PE_GATE_OFF;
        else if (i==3) a.gate=PE_GATE_BOOT;
        else if (i<15) a.duty.x[i-9]=nextafterf(0.1f,0);
        else if (i<21) a.duty.x[i-15]=nextafterf(0.9f,1);
        else a.duty.x[i-21]=NAN;
        uint16_t counts[6];
        memcpy(counts,old,sizeof old);
        CHECK(pe_pwm_compare(&a,r.active.config.bridge,10000,counts)==(i>=9 && i<21));
        if (i>=9 && i<21) {
            for (int k=0; k<6; ++k)
                CHECK(counts[k]==(k==(i-9)%6 ? (i<15 ? 1000 : 9000) : 5000));
        } else CHECK(!memcmp(counts,old,sizeof old));
    }
    CHECK(pe_rte_finish(&r,&prepared,&w,&o,PE_OK)==PE_OK && !r.pwm.inhibited);
    CHECK(!memcmp(r.pwm.compare,expected,sizeof expected));
    CHECK(CtrlSw_Exec(NULL,&r.active,&in,false,&o)==PE_INVALID && !o.request.valid);
    CHECK(CtrlSw_Exec(&r.drive,&r.active,&in,false,NULL)==PE_INVALID);
    CHECK(!CurCmdGen_Exec(NULL,&in,o.motion,&r.drive.control.speed,&o.command) && !o.command.valid);
    CHECK(!CurCmdGen_Exec(&r.active,&in,o.motion,&r.drive.control.speed,NULL));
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

    PeMotionState h={0};
    PeMotion m={0};
    CHECK(!MotionFbk_Upd(&h,&p,-0.001f,0,&m) && !MotionFbk_Upd(&h,&p,PE_TAU_F,0,&m));
    PeDriveConfig cfg=c;
    cfg.zero=128*PE_TAU_F;
    CHECK(AswParam_Build(&cfg,1,&p) && !MotionFbk_Upd(&h,&p,1,0,&m) && !h.started);
    cfg.zero=0;
    cfg.speed_tau=1e-7f;
    CHECK(AswParam_Build(&cfg,1,&p) && p.alpha==1);
    CHECK(MotionFbk_Upd(&h,&p,0,0,&m) && MotionFbk_Upd(&h,&p,0.01f,100,&m));
    CHECK(MotionFbk_Upd(&h,&p,0.01f,200,&m) && m.ready && m.rpm==0);
    const PeTiming t={50,{50,60},200,{250,260},1,1};
    PeAngles a;
    m=(PeMotion){0,0,100,true};
    CHECK(!PhaseAngle_Calc(NULL,&t,m,&a) && !PhaseAngle_Calc(&p,NULL,m,&a));
    CHECK(!PhaseAngle_Calc(&p,&t,m,NULL) && !PhaseAngle_Calc(&p,&t,(PeMotion){0},&a));
    for (int j=0;j<9;++j) {
        PeTiming v=t;
        PeMotion input=m;
        if (j==0) v.sample_us[1]+=11;
        if (j==1) v.sample_us[1]=29;
        if (j==2) v.center_us[1]=451;
        if (j==3) v.sample_us[0]=v.sample_us[1]=50U-251U;
        if (j==4) v.load_us=v.center_us[0]=v.center_us[1]=50U-251U;
        if (j==5 || j==6) input.omega=1e7f;
        if (j==5) v.sample_us[0]=v.sample_us[1]=150;
        if (j==7) v.sample_us[1]=49;
        if (j==8) v.load_us=v.center_us[0]=v.center_us[1]=49;
        a.sample[0]=a.center[0]=9;
        CHECK(PhaseAngle_Calc(&p,&v,input,&a)==(j>=7));
        if (j<7) CHECK(a.sample[0]==9 && a.center[0]==9);
        if (j==7) CHECK(NEAR(a.sample[1],pe_angle_wrap(-1e-4f-p.shift)));
        if (j==8) CHECK(NEAR(a.center[0],pe_angle_wrap(-1e-4f)));
    }
    return 0;
}

/* 从速度到期拍的真实提交值分叉，分别验证准入、调节后故障和出口跳闸。 */
static int regulator_reset(void)
{
    PeDriveConfig c=ProductConfig_Default();
    c.torque_rate=10000;
    PeDriveRte run;
    PeDriveOutput o;
    CHECK(pe_drive_init(&run,&c,1,0,1)==PE_OK);
    for (uint32_t k=0;k<=9;++k) {
        PeDriveInput in=frame(&run,k);
        in.command.source=PE_SPEED;
        in.command.target=120;
        in.phase=(PePhases){{0.3f,-0.1f,-0.2f,0,0,0}};
        CHECK(step(&run,in,&o)==PE_OK && !o.faults);
    }
    CHECK(o.request.permit && !check_running(&run.drive));
    const PeDriveOutput issued=o;
    PeDriveInput in=frame(&run,10);
    in.command.source=PE_SPEED;
    in.command.target=120;
    PeWindowState w=pe_pc_window(&in);
    ++w.load_id;
    PeDriveRte r=run;
    CHECK(pe_rte_fast_step(&r,&in,&w,&o)==PE_REJECTED && r.pwm.inhibited);
    CHECK(!o.faults && r.drive.mode==PE_RUN && r.calls==run.calls);
    CHECK(r.drive.control.current.integral.x[PE_MQ]==run.drive.control.current.integral.x[PE_MQ] && r.drive.control.speed.valid);
    for (int split=0;split<2;++split) {
        r=run;
        PeDriveInput missing=in, prepared;
        missing.present=false;
        const PeStatus result=split ? pe_rte_begin(&r,&missing,&w,&o,&prepared) :
                                      pe_rte_fast_step(&r,&missing,&w,&o);
        CHECK(result==PE_REJECTED && r.calls==run.calls && r.sample==run.sample);
        CHECK(r.pwm.inhibited && !o.request.permit && !o.command.valid && o.faults==PE_F_FRAME);
        CHECK(r.drive.mode==PE_FAILURE && r.drive.first_event==10 && stopped(&r.drive));
        CHECK(r.drive.motion.time_us==run.drive.motion.time_us && r.drive.motion.rpm.valid);
        CHECK(CtrlSw_ParamValid(&r.drive,&r.active));
        pe_rte_inhibit(&r,&o,PE_F_TRIP,11);
        CHECK(o.faults==(PE_F_FRAME|PE_F_TRIP) && r.drive.first_cause==PE_F_FRAME);
        CHECK(r.drive.first_event==10 && stopped(&r.drive));
    }
    r=run;
    PeDriveInput dup=frame(&r,9);
    CHECK(step(&r,dup,&o)==PE_DUPLICATE && !r.pwm.inhibited && r.drive.control.speed.valid);
    dup.trip_mask=1;
    CHECK(step(&r,dup,&o)==PE_DUPLICATE && r.pwm.inhibited && stopped(&r.drive));
    CHECK(o.faults==PE_F_TRIP && r.calls==run.calls);

    r=run;
    PeDriveInput off=in;
    off.command.enable=false;
    CHECK(step(&r,off,&o)==PE_OK && o.mode==PE_STANDBY && !o.faults && stopped(&r.drive));
    CHECK(o.old.x[PE_MQ]==run.drive.control.current.integral.x[PE_MQ]);
    r=run;
    PeDriveInput late=in;
    late.time.center_us[0]+=c.prediction_us;
    CHECK(step(&r,late,&o)==PE_OK && !o.faults && !o.request.permit && !r.drive.control.current.previous);
    CHECK(r.drive.control.current.integral.x[PE_MQ]==0 && r.drive.control.speed.valid && r.drive.control.published);

    r=run;
    PeDriveInput trip=in;
    trip.trip_mask=2;
    CHECK(step(&r,trip,&o)==PE_OK && o.faults==PE_F_TRIP && r.drive.trip_bridge==2);
    CHECK(o.old.x[PE_MQ]==run.drive.control.current.integral.x[PE_MQ] && stopped(&r.drive));
    CHECK(step(&r,frame(&r,11),&o)==PE_OK && o.mode==PE_FAILURE && stopped(&r.drive));
    CHECK(r.drive.entered_us==trip.now_us && r.drive.motion.time_us==1100);

    r=run;
    o=issued;
    pe_rte_inhibit(&r,&o,PE_F_TRIP,9);
    CHECK(o.request.permit && o.request.valid && o.command.valid && o.loop_called && r.pwm.inhibited);
    CHECK(o.control.next.x[PE_MQ]==run.drive.control.current.integral.x[PE_MQ] && stopped(&r.drive));
    CHECK(r.drive.mode==PE_FAILURE && !r.drive.edges.low_reset && r.drive.first_event==9);
    for (uint32_t k=10;k<=15;++k) {
        PeDriveInput x=frame(&r,k);
        x.command.enable=k>=14;
        x.command.reset=x.reset_authorized=k==11;
        CHECK(step(&r,x,&o)==PE_OK && r.drive.first_cause==PE_F_TRIP);
        CHECK(o.old.x[PE_MQ]==0 && o.request.permit==(k==15));
        if (k<14) CHECK(stopped(&r.drive));
        if (k==10) CHECK(o.mode==PE_FAILURE && r.drive.edges.low_reset);
        if (k==11) CHECK(o.mode==PE_INIT && !r.drive.latched);
        if (k==14) CHECK(o.mode==PE_RUN && r.drive.control.current.previous && !o.loop_called);
    }
    return 0;
}

int Test_Case_Step(const char *Case_Name)
{
    if (!strcmp(Case_Name, "bus_protection")) return bus_protection();
    if (!strcmp(Case_Name, "trace")) return trace();
    if (!strcmp(Case_Name, "timing")) return timing();
    if (!strcmp(Case_Name, "motion_division")) return motion_division();
    if (!strcmp(Case_Name, "pwm_permission")) return pwm_permission();
    if (!strcmp(Case_Name, "admission")) return admission() || regulator_reset();
    if (!strcmp(Case_Name, "commands")) return commands();
    if (!strcmp(Case_Name, "electrical")) return electrical();
    if (!strcmp(Case_Name, "speed")) return speed();
    if (!strcmp(Case_Name, "bootstrap")) return bootstrap();
    if (!strcmp(Case_Name, "calibration")) return calibration();
    if (!strcmp(Case_Name, "snapshot")) return snapshot();
    if (!strcmp(Case_Name, "isolation")) return isolation();
    if (!strcmp(Case_Name, "qualification")) return qualification();
    if (!strcmp(Case_Name, "publication")) return publication();
    if (!strcmp(Case_Name, "rate_update")) return rate_update();
    if (!strcmp(Case_Name, "dynamic_limits")) return dynamic_limits();
    return 2;
}
