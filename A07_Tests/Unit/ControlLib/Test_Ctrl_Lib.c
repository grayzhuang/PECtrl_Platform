/* SPDX-License-Identifier: Apache-2.0 */
#include "Test_Common.h"
#include "Cur_Cmd_Gen.h"
#include "Flt_Diag.h"
#include "Flt_Diag_Internal.h"
#include "PI_Reg.h"
#include <float.h>

static int diagnostic(void)
{
    CHECK(pe_fault_high(380,380,300).trip && pe_fault_high(300,380,300).healthy);
    PeJudge j = pe_fault_high(350,380,300);
    CHECK(j.valid && !j.trip && !j.healthy);
    CHECK(!pe_fault_high(NAN,380,300).valid && !pe_fault_high(1,2,2).valid);
    CHECK(pe_fault_low(0,1,2).trip && pe_fault_low(2,1,2).healthy);
    CHECK(!pe_fault_low(0,2,1).valid);
    PeWindow w = {0.6f,0.8f,2.6f,2.8f,true,false};
    CHECK(pe_fault_window(0.6f,&w).low && !pe_fault_window(2.8f,&w).high);
    CHECK(pe_fault_window(0.8f,&w).judge.healthy && pe_fault_window(2.6f,&w).judge.healthy);
    CHECK(pe_fault_window(2.9f,&w).high && !pe_fault_window(NAN,&w).judge.valid);
    w.release_low = 2.7f;
    CHECK(!pe_fault_window(2,&w).judge.valid);
    CHECK(!pe_fault_timeout(49,40,10) && pe_fault_timeout(50,40,10) && pe_fault_timeout(0,0,0));
    CHECK(!pe_fault_timeout(1,UINT32_MAX-1,4) && pe_fault_timeout(2,UINT32_MAX-1,4));
    for (int i = 0; i < 16; ++i)
        CHECK(pe_fault_latch(i&1,i&2,i&4,i&8) == ((i&2) || ((i&1) && (i&12)!=12)));

    /* 回绕处由独立期望核对两种入口，保持和断样均不提供新的连续时间。 */
    const PeEvidence samples[] = {
        {PE_NEW,UINT32_MAX-99,true,false,true,true,false,false},
        {PE_HOLD,0,true,false,true,true,false,false},
        {PE_NEW,100,true,false,true,true,false,false},
        {PE_BREAK,200,false,false,true,true,false,false},
        {PE_NEW,300,false,true,true,true,false,false},
        {PE_NEW,500,false,true,true,true,false,false},
        {PE_BREAK,600,false,false,true,true,false,true}
    };
    const PeTimer direction[] = {PE_TIMER_ON,PE_TIMER_ON,PE_TIMER_IDLE,PE_TIMER_IDLE,
                                 PE_TIMER_OFF,PE_TIMER_IDLE,PE_TIMER_IDLE};
    CHECK(!pe_fault_confirm(NULL,samples[0],200,200));
    for (int path=0;path<2;++path) {
        PeConfirm result={0};
        for (int n=0;n<7;++n) {
            const bool ok = path ? Flt_Prot_Step(&result,&samples[n],200,200) :
                                   pe_fault_confirm(&result,samples[n],200,200);
            CHECK(ok==(n!=3 && n!=6) && result.timer==direction[n]);
            CHECK(result.start==(n<4 ? UINT32_MAX-99 : 300U));
            CHECK(result.confirmed==((n>=2 && n<=4) || n==6) && result.release_ok==(n==5));
        }
    }
    PeConfirm s = {0};
    const float phase[] = {7,12,13,12,8,7,7,7,7};
    bool latched = false;
    for (uint32_t n = 0; n < 9; ++n) {
        PeEvidence e = {PE_NEW,n*100,phase[n]>=12,phase[n]<8,true,true,false,false};
        CHECK(pe_fault_confirm(&s,e,200,200));
        latched = pe_fault_latch(latched,s.confirmed,s.release_ok,n==8);
        CHECK(s.confirmed == (n>=3 && n<=6) && latched == (n>=3 && n<=7));
        CHECK(s.release_ok == (n>=7));
    }
    PeEvidence e = {PE_NEW,0,true,false,true,true,false,false};
    CHECK(pe_fault_confirm(&s,e,200,200) && !s.confirmed);
    e.tick = 200;
    e.kind = PE_HOLD;
    CHECK(pe_fault_confirm(&s,e,200,200) && !s.confirmed);
    e.kind = PE_NEW;
    e.gap_before = true;
    CHECK(pe_fault_confirm(&s,e,200,200) && s.start==200 && !s.confirmed);
    e.kind = PE_BREAK;
    CHECK(!pe_fault_confirm(&s,e,200,200) && s.timer==PE_TIMER_IDLE);
    e.force_trip = true;
    CHECK(!pe_fault_confirm(&s,e,200,200) && s.confirmed && !s.release_ok);
    return 0;
}

static int signal(void)
{
    /* 用双精度公式独立求值，最后一次舍入到单精度。 */
    const double pi = acos(-1.0);
    const struct { float value; double expected; } constants[] = {
        {PE_PI_F,pi}, {PE_TAU_F,2*pi}, {PE_PI_DIV_6_F,pi/6}, {PE_RAD_S_TO_RPM_F,30/pi},
        {PE_INV_3_F,1.0/3}, {PE_TWO_DIV_3_F,2.0/3}, {PE_SQRT2_DIV_3_F,sqrt(2.0)/3},
        {PE_SQRT3_F,sqrt(3.0)}, {PE_INV_SQRT3_F,1/sqrt(3.0)}
    };
    for (size_t i=0; i<sizeof constants/sizeof constants[0]; ++i)
        CHECK(constants[i].value == (float)constants[i].expected);
    float ramp = 0;
    const float x[] = {3,3,-2,-2}, y[] = {2,3,2,1};
    for (int i = 0; i < 4; ++i)
        CHECK(pe_ramp_step(x[i], (PeRange){-3,i==3?1.0f:3.0f},200,100,0.01f,&ramp).value == y[i]);
    CHECK(!pe_ramp_step(3,(PeRange){-1,1},-1,0,1,&ramp).valid && ramp==1);
    CHECK(!pe_limit(3,(PeRange){-2,3}).limited && pe_limit(3.1f,(PeRange){-2,3}).limited);
    CHECK(!pe_limit(0,(PeRange){2,-3}).valid && !pe_limit(INFINITY,(PeRange){0,1}).valid);
    PeFilter f = {0};
    CHECK(pe_lpf_step(8,0.25f,&f).value==8 && pe_lpf_step(12,0.25f,&f).value==9);
    CHECK(f.value==9 && pe_lpf_step(12,0.25f,&f).value==9.75f);
    CHECK(!pe_lpf_step(NAN,0.25f,&f).valid);
    f.valid = false;
    CHECK(pe_lpf_step(4,0.25f,&f).value==4 && !pe_lpf_step(4,0,&f).valid);
    CHECK(NEAR(pe_angle_wrap(-PE_PI_F/2),1.5*PE_PI_F) && pe_angle_wrap(PE_TAU_F)==0);
    float u, next;
    CHECK(pe_pi_step(2,1,0.5f,-3,3,0.5f,&u,&next) && u==2.5f && next==1);
    CHECK(pe_pi_step(2,1,0.5f,-3,3,next,&u,&next) && u==3 && next==1);
    return 0;
}

static int transform(void)
{
    const float angle[2] = {0,-PE_PI_F/6};
    PePhases v = {{0,1.7320508f,-1.7320508f,1,1,-2}}, back;
    PeAxes i;
    CHECK(pe_phase_to_axes(&v,angle,&i) && pe_axes_to_phase(&i,angle,&back));
    for (int n = 0; n < 4; ++n) CHECK(NEAR(i.x[n],n==1?2:0));
    for (int n = 0; n < 6; ++n) CHECK(NEAR(back.x[n],v.x[n]));
    /* 外部角度仍需归一化，任一角失效不得写一半。 */
    const float turns = 128.0f*PE_TAU_F;
    const float edges[] = {-PE_TAU_F/4,PE_TAU_F,-turns,turns,
                           nextafterf(turns,INFINITY),nextafterf(-turns,-INFINITY),NAN,INFINITY};
    for (int k=0;k<8;++k) {
        const float a[2] = {0,edges[k]};
        PeAxes axes = {{5,6,7,8}};
        PePhases p = {{9,8,7,6,5,4}};
        CHECK(pe_phase_to_axes(&v,a,&axes)==(k<4));
        CHECK(pe_axes_to_phase(&i,a,&p)==(k<4));
        if (k<4) {
            CHECK(NEAR(p.x[3],k ? 0 : 2) && NEAR(p.x[4],k ? 1.7320508 : -1));
            CHECK(NEAR(axes.x[0],k ? 0.5 : -0.8660254));
        } else {
            for (int j=0;j<4;++j) CHECK(axes.x[j]==5+j);
            for (int j=0;j<6;++j) CHECK(p.x[j]==9-j);
        }
    }
    for (int k = 0; k < 17; ++k) {
        const float a[2] = {k*PE_PI_F/8,k*PE_PI_F/8-PE_PI_F/6};
        for (int n = 0; n < 6; ++n) {
            const double t = a[n/3] - (n%3)*2.094395102393195;
            v.x[n] = (float)((n<3?1:-3)*cos(t) - (n<3?2:4)*sin(t));
        }
        CHECK(pe_phase_to_axes(&v,a,&i) && pe_axes_to_phase(&i,a,&back));
        CHECK(NEAR(i.x[0],-1) && NEAR(i.x[1],3) && NEAR(i.x[2],-2) && NEAR(i.x[3],1));
        for (int n = 0; n < 6; ++n) CHECK(NEAR(back.x[n],v.x[n]));
    }
    /* 两桥零角同输入，独立按单精度倒数及乘积分别舍入。 */
    const float zero[2] = {0,0};
    v = (PePhases){{2,1,-2,2,1,-2}};
    CHECK(pe_phase_to_axes(&v,zero,&i));
    CHECK(i.x[PE_MD] == 1.6666667461395264f && i.x[PE_MQ] == 1.7320507764816284f);
    CHECK(i.x[PE_DD] == 0 && i.x[PE_DQ] == 0);
    PeDq currents[2] = {{-3,4},{1,2}};
    CHECK(pe_dual_to_cmdm(currents,&i) && i.x[2]==2 && i.x[3]==-1);
    v.x[5] = NAN;
    CHECK(!pe_phase_to_axes(&v,angle,&i));
    return 0;
}

static const PeBridge ten = {10,1,3,0,{0.1f,0.9f}};
static const PeMachine machine = {0.1f,0.05f,{{0.002f,0.003f,0.001f,0.0015f}},4};

static int modulation(void)
{
    PeBridge bridge[2] = {ten, ten};
    PePhases v = {{6,0,-6,3,0,-3}};
    PeModulation m;
    CHECK(pe_modulate(&v,bridge,&m) && NEAR(m.scale,2.0/3) && m.limiting==1);
    const double ideal[] = {0.9,0.5,0.1,0.7,0.5,0.3};
    for (int n = 0; n < 6; ++n) CHECK(NEAR(m.duty.x[n],ideal[n]));
    v.x[0] = 3; v.x[2] = -3;
    bridge[1].dc = 5;
    CHECK(pe_modulate(&v,bridge,&m) && m.limiting==2);
    for (int n = 0; n < 6; ++n) CHECK(NEAR(m.duty.x[n],ideal[(n+3)%6]));
    /* 两桥交换与幅值上界。三相相等时跨度为零，可单独观测输入域。 */
    bridge[0].dc=5; bridge[1].dc=10;
    CHECK(pe_modulate(&v,bridge,&m) && m.limiting==1);
    for (int j=0;j<6;++j) CHECK(NEAR(m.duty.x[j],ideal[j]));
    PePhases same = {{0}};
    const float edge = FLT_MAX*0.5f;
    for (int j=0;j<3;++j) same.x[j]=edge;
    CHECK(pe_modulate(&same,bridge,&m) && m.scale==1 && m.duty.x[0]==0.5f);
    same.x[2]=nextafterf(edge,INFINITY);
    CHECK(!pe_modulate(&same,bridge,&m));
    same.x[2]=NAN;
    CHECK(!pe_modulate(&same,bridge,&m));
    bridge[0].dc=10; bridge[1].dc=5;
    CHECK(pe_modulate(&v,bridge,&m));
    bridge[1].dc = NAN;
    CHECK(!pe_modulate(&v,bridge,&m));
    bridge[0].dc = bridge[1].dc = 300;
    v = (PePhases){{155,0,-155,0,0,0}};
    CHECK(pe_modulate(&v,bridge,&m) && m.corrected);
    CHECK(m.first==0.774193525f && m.scale==m.first && m.duty.x[2]==0.1f);
    v.x[0] = FLT_MAX;
    CHECK(!pe_modulate(&v,bridge,&m));
    v = (PePhases){{0}};
    CHECK(pe_modulate(&v,bridge,&m) && m.scale==1 && m.duty.x[5]==0.5f);

    /* W 触发限幅，不改变已计算的 ABC 和共同电压比例。 */
    bridge[0] = (PeBridge){10,1,3,0,{0.125f,0.875f}};
    v = (PePhases){{3,0,-3,155,0,-155}};
    CHECK(pe_modulate(&v,bridge,&m) && m.corrected && m.limiting==2);
    CHECK(m.duty.x[5]==0.1f && m.first==0.774193525f && m.scale==m.first);
    CHECK(m.duty.x[0]==0.5f + (m.first*3.0f)/10.0f);
    const PeModulation saved=m;
    v.x[5]=NAN;
    CHECK(!pe_modulate(&v,bridge,&m) && !memcmp(&m.duty,&saved.duty,sizeof m.duty));
    /* 非对称区间，上下两端同时外溢。未受限桥仍保持自己的中点。 */
    bridge[0]=(PeBridge){3,1,3,0,{0.2f,0.7f}};
    v=(PePhases){{21,0,-21,0,0,0}};
    CHECK(pe_modulate(&v,bridge,&m) && m.corrected && m.limiting==1);
    CHECK(m.first==0.0357142873f && m.scale==m.first);
    CHECK(m.duty.x[0]==0.7f && m.duty.x[1]==0.45f && m.duty.x[2]==0.2f);
    for (int i=3; i<6; ++i) CHECK(m.duty.x[i]==0.5f);
    /* 异母线、异区间、异中心。ABC 限幅时 UVW 仍用本桥中心和公共比例。 */
    bridge[0] = (PeBridge){8,1,3,0,{0.125f,0.875f}};
    bridge[1] = (PeBridge){16,1,3,0,{0.375f,0.875f}};
    v = (PePhases){{6,0,-6,1,5,9}};
    CHECK(pe_modulate(&v,bridge,&m) && m.scale==0.5f && m.limiting==1 && !m.corrected);
    const float expected[] = {0.875f,0.5f,0.125f,0.5f,0.625f,0.75f};
    for (int n = 0; n < 6; ++n) CHECK(m.duty.x[n]==expected[n]);
    return 0;
}

/* 先乘后除的边界判定。倒数只在本测试中作非等价反例。 */
static int modulation_division(void)
{
    const float dc[]={9,26,300,3,23};
    const float amp[]={4,11,155,3,21};
    const float initial[]={0.899999976f,0.945454538f,0.774193525f,0.350000024f,0.438095242f};
    PeBridge b[2]={ten,ten};
    for (int i=0; i<5; ++i) {
        b[0].dc=b[1].dc=dc[i];
        b[0].duty=b[1].duty=i==3 ? (PeRange){0.15f,0.85f} : ten.duty;
        const PePhases v={{amp[i],0,-amp[i],0,0,0}};
        PeModulation m={.scale=-1, .duty={{11,22,33,44,55,66}}};
        CHECK(pe_modulate(&v,b,&m));
        CHECK(m.first==initial[i] && m.scale==m.first && m.limiting==1 && m.corrected==(i>=2));
        CHECK(m.duty.x[0]==b[0].duty.high && m.duty.x[1]==0.5f);
        for (int k=3; k<6; ++k) CHECK(m.duty.x[k]==0.5f);
        if (i>=2) {
            CHECK(m.duty.x[2]==b[0].duty.low);
        } else {
            const float inv=1.0f/dc[i];
            CHECK(m.first==m.scale && m.duty.x[2]==0.100000024f);
            CHECK(0.5f-(m.first*amp[i])*inv==0.099999994f);
            const float retry=0.5f-(nextafterf(m.first,0)*amp[i])*inv;
            CHECK((retry>=0.1f)==(i==0));
        }
    }
    b[0]=b[1]=ten;
    const PePhases v={{0}};
    PeModulation m;
    CHECK(pe_modulate(&v,b,&m) && m.scale==1 && !m.corrected && m.limiting==0);
    b[1].dc=b[1].dc_min;
    CHECK(!pe_modulate(&v,b,&m));
    b[1].dc=NAN;
    CHECK(!pe_modulate(&v,b,&m));
    return 0;
}

static int current(void)
{
    PeAxes ff, zero = {{0}}, fb = {{-1,2,1,-2}};
    CHECK(pe_decouple(&machine,fb,100,&ff));
    const float ref[] = {-0.6f,4.8f,0.3f,0.1f};
    for (int n = 0; n < 4; ++n) CHECK(NEAR(ff.x[n],ref[n]));
    CHECK(pe_decouple(&machine,fb,-100,&ff));
    for (int n = 0; n < 4; ++n) CHECK(NEAR(ff.x[n],-ref[n]));
    PeCurrentGains g = {{{2,2,2,2}},{{0.2f,0.2f,0.2f,0.2f}},{{-5,5},{-5,5},{-5,5},{-5,5}},false};
    PeRegulation reg;
    fb = (PeAxes){{0,0,0,0.5f}};
    CHECK(pe_current_step(&machine,&g,zero,fb,0,zero,&reg));
    CHECK(reg.voltage.x[3]==-1 && NEAR(reg.next.x[3],-0.1));
    PeDq u[2];
    CHECK(pe_cmdm_to_dual(&reg.voltage,u) && u[0].q==1 && u[1].q==-1);
    PeRegulation candidate;
    g.decouple = true;
    CHECK(pe_current_step(&machine,&g,zero,fb,100,zero,&reg));
    CHECK(pe_current_step_ref(&machine,&g,&zero,&fb,100,&zero,&candidate));
    CHECK(candidate.limited==reg.limited);
    for (int i=0; i<PE_AXES; ++i) {
        CHECK(candidate.raw.x[i]==reg.raw.x[i] && candidate.next.x[i]==reg.next.x[i]);
        CHECK(candidate.voltage.x[i]==reg.voltage.x[i]);
        CHECK(candidate.feedforward.x[i]==reg.feedforward.x[i]);
    }
    CHECK(!pe_current_step_ref(&machine,&g,&zero,NULL,0,&zero,&candidate));
    /* 最后一轴失败，前面三轴的候选也不得交付。 */
    candidate.next = (PeAxes){{1,2,3,4}};
    g.kp.x[3] = NAN;
    CHECK(!pe_current_step(&machine,&g,zero,fb,0,zero,&reg));
    CHECK(!pe_current_step_ref(&machine,&g,&zero,&fb,0,&zero,&candidate));
    for (int i=0; i<PE_AXES; ++i) CHECK(candidate.next.x[i]==i+1);
    /* 先区分静态域错误，再让合法增益在前三轴完成后才溢出。 */
    g.kp.x[3]=2;
    fb.x[3]=-2;
    unsigned char before[sizeof candidate];
    memcpy(before,&candidate,sizeof candidate);
    for (int k=0;k<9;++k) {
        PeCurrentGains bad=g;
        PeAxes old=zero;
        PeMachine motor=machine;
        float omega=0;
        if (k==0) bad.kp.x[3]=-1;
        if (k==1) bad.ki_ts.x[3]=INFINITY;
        if (k==2) bad.voltage[3]=(PeRange){0,0};
        if (k==3) bad.voltage[3]=(PeRange){1,2};
        if (k==4) old.x[3]=NAN;
        if (k==5) bad.kp.x[3]=FLT_MAX;
        if (k==6) bad.ki_ts.x[3]=FLT_MAX;
        if (k==7) { motor.inductance.x[3]=FLT_MAX; omega=1; }
        if (k==8) { bad.decouple=false; omega=NAN; }
        CHECK(!pe_current_step_ref(&motor,&bad,&zero,&fb,omega,&old,&candidate));
        CHECK(!memcmp(before,&candidate,sizeof candidate));
    }
    g.decouple=false;
    zero.x[3]=0.5f;
    CHECK(pe_current_step_ref(&machine,&g,&zero,&fb,0,&zero,&candidate));
    CHECK(candidate.raw.x[3]==5.5f && candidate.voltage.x[3]==5 && candidate.limited==8);
    for (int j=0;j<4;++j) CHECK(candidate.feedforward.x[j]==0);
    return 0;
}

static int allocation(void)
{
    PeMachine m = machine;
    PeBridge b[2] = {ten,ten};
    PeSearch s = {0};
    s.torque = (PeRange){-3,3};
    s.min_d = -3; s.min_factor = 0.01f; s.count = s.weakening_start = 1;
    PePoint p;
    /* 表可非单调。最小 d 在中间，必须在取首个可行点以前淘汰坏组合。 */
    s.count=3;
    s.points[1]=-2;
    s.points[2]=-0.25f;
    m.inductance.x[PE_MD]=0.03f;
    CHECK(pe_search_valid(&s) && !pe_current_command(&m,&s,b,0,0,0,NULL,&p));
    CHECK(!pe_current_command_in_range(&m,&s,(PeRange){-1,1},b,0,0,0,NULL,&p));
    m=machine;
    CHECK(pe_current_command(&m,&s,b,0,0,0,NULL,&p));
    s.count=1;
    s.points[1]=s.points[2]=0;
    /* 先回绕输入角会错误地放过超过 128 周的谐波新角。 */
    PeSearch harmonic=s;
    harmonic.harmonic_count=1;
    harmonic.harmonic_speed=100;
    harmonic.harmonics[0]=(PeHarmonic){2,0.25f,0};
    CHECK(pe_current_command(&m,&harmonic,b,0,PE_TAU_F,0,NULL,&p));
    CHECK(NEAR(p.current.x[PE_DD],0.25) && NEAR(p.current.x[PE_DQ],0));
    CHECK(!pe_current_command(&m,&harmonic,b,0,65*PE_TAU_F,0,NULL,&p));
    CHECK(!pe_current_command(&m,&s,b,0,INFINITY,0,NULL,&p));
    PeSearch full=s;
    full.count=full.weakening_start=PE_MAX_POINTS;
    full.harmonic_count=PE_MAX_HARMONICS;
    full.harmonic_speed=100;
    for (int i=0;i<PE_MAX_HARMONICS;++i) full.harmonics[i].order=6;
    CHECK(pe_current_command(&m,&full,b,0,0,1.2f,NULL,&p) && NEAR(p.estimate,1.2));
    ++full.count;
    CHECK(!pe_current_command(&m,&full,b,0,0,1.2f,NULL,&p));
    --full.count;
    ++full.harmonic_count;
    CHECK(!pe_current_command(&m,&full,b,0,0,1.2f,NULL,&p));
    --full.harmonic_count;
    full.points[0]=1;
    CHECK(!pe_current_command(&m,&full,b,0,0,1.2f,NULL,&p));
    full.points[0]=0;
    full.harmonics[3].amplitude=NAN;
    CHECK(!pe_current_command(&m,&full,b,0,0,1.2f,NULL,&p));
    const PeRange narrow = {-1,1};
    const PeDq outside = {0,2};
    CHECK(!pe_current_command_in_range(&m,&s,narrow,b,0,0,1.2f,NULL,&p));
    CHECK(!pe_current_command_in_range(&m,&s,narrow,b,0,0,0,&outside,&p));
    CHECK(!pe_current_command_in_range(&m,&s,(PeRange){-4,3},b,0,0,0,NULL,&p));
    CHECK(!pe_current_command_in_range(&m,&s,(PeRange){1,2},b,0,0,1,NULL,&p));
    CHECK(pe_current_command_in_range(&m,&s,narrow,b,0,0,-0.6f,NULL,&p));
    CHECK(s.torque.low==-3 && s.torque.high==3 && NEAR(p.estimate,-0.6));
    for (int n = -1; n <= 1; ++n) {
        CHECK(pe_current_command(&m,&s,b,0,0,1.2f*n,NULL,&p));
        CHECK(NEAR(p.current.x[1],2*n) && NEAR(p.estimate,1.2*n));
    }
    b[1].peak = 1.5f;
    CHECK(!pe_current_command(&m,&s,b,0,0,1.2f,NULL,&p));
    s.derate = true;
    CHECK(pe_current_command(&m,&s,b,0,0,1.2f,NULL,&p) && p.derated && NEAR(p.estimate,0.9));
    PeDq direct = {0,2};
    CHECK(!pe_current_command(&m,&s,b,0,0,0,&direct,&p));
    /* 两桥电压半径均恰为 1 V。第二组的首根回代超界一格。 */
    b[0]=b[1]=(PeBridge){1.732050895690918f,1,2,0,{0,1}};
    m.resistance=1;
    CHECK(pe_current_command(&m,&s,b,0,0,1.2f,NULL,&p) && p.derated &&
          p.current.x[PE_MQ]==1);
    m.resistance=1.05f;
    CHECK(pe_current_command(&m,&s,b,0,0,1.2f,NULL,&p) && p.derated &&
          p.current.x[PE_MQ]==0.9523810148239136f);
    m=machine;
    b[0]=b[1]=ten; s.derate=false;
    s.count = s.weakening_start = 2; s.points[1] = -0.5f;
    m.inductance.x[0] = 0.005f; m.inductance.x[1] = 0.015f;
    CHECK(pe_current_command(&m,&s,b,0,0,1.2f,NULL,&p));
    CHECK(p.current.x[0]==-0.5f && NEAR(p.current.x[1],20.0/11));
    s.weakening_start = 1; s.points[1] = -1;
    m.inductance.x[0] = m.inductance.x[1] = 0.01f;
    b[0].dc = b[1].dc = 5*1.7320508f/0.8f;
    CHECK(pe_current_command(&m,&s,b,100,0,1.2f,NULL,&p) && p.weakening && p.current.x[0]==-1);
    b[0].dc = b[1].dc = 6*1.7320508f/0.8f;
    CHECK(pe_current_command(&m,&s,b,100,0,1.2f,NULL,&p) && !p.weakening);
    s.harmonic_count = 1; s.harmonic_speed = 200;
    s.harmonics[0] = (PeHarmonic){2,0.2f,0};
    /* 正的差模附加转矩仅越过本拍上限，保留基波并撤销注入。 */
    m.inductance.x[PE_DD] = 0.01f;
    const PeRange at_limit = {-3,1.2f};
    CHECK(pe_current_command_in_range(&m,&s,at_limit,b,0,PE_PI_F/8,1.2f,NULL,&p));
    CHECK(p.injection_removed && p.current.x[PE_DD]==0 && p.current.x[PE_DQ]==0);
    CHECK(pe_current_command(&m,&s,b,0,PE_PI_F/8,1.2f,NULL,&p) && p.estimate>1.2f);
    CHECK(pe_current_command(&m,&s,b,0,0,1.2f,NULL,&p) && NEAR(p.current.x[2],0.2));
    CHECK(pe_current_command(&m,&s,b,0,PE_PI_F/4,1.2f,NULL,&p) && NEAR(p.current.x[3],0.2));
    b[1].peak = 2.1f;
    CHECK(pe_current_command(&m,&s,b,0,PE_PI_F/4,1.2f,NULL,&p) && p.injection_removed);
    return 0;
}

int main(int argc, char **argv)
{
    if (argc != 2) return 2;
    if (!strcmp(argv[1],"diagnostic")) return diagnostic();
    if (!strcmp(argv[1],"signal")) return signal();
    if (!strcmp(argv[1],"transform")) return transform();
    if (!strcmp(argv[1],"modulation")) return modulation();
    if (!strcmp(argv[1],"modulation_division")) return modulation_division();
    if (!strcmp(argv[1],"current")) return current();
    if (!strcmp(argv[1],"allocation")) return allocation();
    return 2;
}
