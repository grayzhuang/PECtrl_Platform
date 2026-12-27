/* SPDX-License-Identifier: Apache-2.0 */
#include "Test_Intf.h"
#include "DTP_Ctrl_Internal.h"
#include "Flt_Diag.h"
#include "Flt_Diag_Internal.h"
#include "PI_Reg.h"
#include <float.h>

#if PE_UNIT_TEST
static int phase_coefficients(void)
{
    /* 两台电机，各扫一整周、两个时刻和正反向码差。 */
    for (int pairs=4; pairs<=5; ++pairs) {
        for (int k=0; k<4096; ++k) {
            const float now=k*(PE_TAU_F/4096);
            for (int step=-20; step<=20; ++step) {
                const float old=((k-step+4096)%4096)*(PE_TAU_F/4096);
                float delta=now-old;
                if (delta>PE_PI_F) delta-=PE_TAU_F;
                if (delta< -PE_PI_F) delta+=PE_TAU_F;
                for (int us=-50; us<=150; us+=200) {
                    const float y=pe_angle_wrap(now*pairs)+delta/(100*1e-6f)*pairs*(us*1e-6f);
                    const float a[2]={pe_angle_wrap(y),pe_angle_wrap(y-PE_PI_DIV_6_F)};
                    PeRotation shared[2], independent[2];
                    UT_phase_trig(a,true,shared);
                    UT_phase_trig(a,false,independent);
                    CHECK(shared[0].c==cosf(a[0]) && shared[0].s==sinf(a[0]));
                    CHECK(independent[1].c==cosf(a[1]) && independent[1].s==sinf(a[1]));
                    CHECK(fabsf(shared[1].c-independent[1].c)<=1e-6f);
                    CHECK(fabsf(shared[1].s-independent[1].s)<=1e-6f);
                }
            }
        }
    }
    return 0;
}
#endif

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
    CHECK(!pe_fault_high(0,NAN,0).valid && !pe_fault_high(0,1,NAN).valid);
    CHECK(!pe_fault_window(0,NULL).judge.valid);
    const PeWindow bad[]={{NAN,1,2,3,false,false},{0,1,2,NAN,false,false},
                          {1,1,2,3,false,false},{0,1,2,2,false,false}};
    for (unsigned i=0;i<sizeof bad/sizeof *bad;++i)
        CHECK(!pe_fault_window(1,&bad[i]).judge.valid);
    w=(PeWindow){0,1,2,3,false,true};
    CHECK(!pe_fault_window(0,&w).low && pe_fault_window(3,&w).high);
    /* 启动两种计时，撤掉相应许可，再给新证据。 */
    for (int trip=0;trip<=1;++trip) {
        PeConfirm state={0};
        PeEvidence e={PE_NEW,1,trip!=0,!trip,true,true,false,false};
        CHECK(pe_fault_confirm(&state,e,10,10));
        CHECK(state.timer==(trip?PE_TIMER_ON:PE_TIMER_OFF));
        e.kind=PE_HOLD; e.detect=!trip; e.recover=trip!=0;
        CHECK(pe_fault_confirm(&state,e,10,10) && state.timer==PE_TIMER_IDLE);
        e.kind=PE_NEW; e.tick=11;
        CHECK(pe_fault_confirm(&state,e,10,10) && state.timer==PE_TIMER_IDLE);
        CHECK(!state.confirmed && !state.release_ok);
        e.trip=e.healthy=true;
        CHECK(!pe_fault_confirm(&state,e,10,10) && !state.release_ok);
    }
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
    const float demand[] = {3,3,-2,-2}, expected[] = {2,3,2,1};
    for (int i = 0; i < 4; ++i)
        CHECK(pe_ramp_step(demand[i], (PeRange){-3,i==3?1.0f:3.0f},200,100,0.01f,&ramp).value == expected[i]);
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
    const float turns[]={-128,-2,-1,-0.0f,0,1,2,128};
    for (unsigned j=0; j<sizeof turns/sizeof turns[0]; ++j) {
        const float t=turns[j]*PE_TAU_F;
        const float x[]={nextafterf(t,-INFINITY),t,nextafterf(t,INFINITY)};
        for (int i=0; i<3; ++i) {
            const float y=pe_angle_wrap(x[i]);
            if (fabsf(x[i])>128*PE_TAU_F) { CHECK(isnan(y)); continue; }
            float ref=fmodf(x[i],PE_TAU_F);
            if (ref<0) ref+=PE_TAU_F;
            if (ref>=PE_TAU_F) ref=0;
            CHECK(!memcmp(&ref,&y,sizeof y));
        }
    }
    CHECK(isnan(pe_angle_wrap(NAN)) && isnan(pe_angle_wrap(INFINITY)));
    float u, next;
    CHECK(pe_pi_step(2,1,0.5f,-3,3,0.5f,&u,&next) && u==2.5f && next==1);
    CHECK(pe_pi_step(2,1,0.5f,-3,3,next,&u,&next) && u==3 && next==1);
    const PeRange unit={-1,1};
    CHECK(!pe_in_range(2,unit) && !pe_limit(0,(PeRange){NAN,1}).valid);
    CHECK(!pe_limit(0,(PeRange){-1,NAN}).valid);
    ramp=0;
    CHECK(!pe_ramp_step(0,unit,1,1,1,NULL).valid);
    CHECK(!pe_ramp_step(0,(PeRange){1,0},1,1,1,&ramp).valid);
    CHECK(!pe_ramp_step(0,unit,1,1,0,&ramp).valid && !pe_ramp_step(0,unit,1,-1,1,&ramp).valid);
    CHECK(!pe_ramp_step(1,unit,FLT_MAX,1,2,&ramp).valid && !ramp);
    CHECK(pe_ramp_step(2,unit,2,1,1,&ramp).limited && ramp==1);
    CHECK(pe_ramp_step(0.1f,(PeRange){0,0.1f},1,1,1,&ramp).limited && ramp==0.1f);
    ramp=-2;
    CHECK(pe_ramp_step(0,unit,0.1f,1,1,&ramp).value==-1);
    ramp=0x1.8p+104f;
    CHECK(!pe_ramp_step(FLT_MAX,(PeRange){0,FLT_MAX},FLT_MAX,1,1,&ramp).valid);
    CHECK(ramp==0x1.8p+104f && !pe_lpf_step(1,1,NULL).valid);
    CHECK(!pe_lpf_step(1,1.1f,&f).valid);
    CHECK(pe_lpf_step(FLT_MAX,1,&f).value==FLT_MAX);
    CHECK(!pe_lpf_step(-FLT_MAX,0.5f,&f).valid && f.value==FLT_MAX);
    return 0;
}

/* 参考相轴直接投影。逆变换另给四轴输入，避免正逆两个错误互相抵消。 */
static int internal_transform(void)
{
    const double pi = acos(-1.0);
    const PeAxes axes = {{-1,3,-2,1}};
    for (int shared=0; shared<=1; ++shared) for (int k=0; k<16; ++k) {
        const double a=k*pi/8, b=shared ? a-pi/6 : a+0.37;
        const float angles[2]={(float)a,(float)(b<0 ? b+2*pi : b)};
        PePhases phase, actual;
        PeAxes feedback;
        for (int n=0; n<6; ++n) {
            const double x=(n<3 ? a : b)-(n%3)*2*pi/3;
            phase.x[n]=(float)((n<3 ? 1 : -3)*cos(x)-(n<3 ? 2 : 4)*sin(x));
        }
        CHECK(Cur_Fbk_Calc(&phase,angles,shared!=0,&feedback));
        for (int i=0; i<4; ++i) CHECK(NEAR(feedback.x[i],axes.x[i]));
        CHECK(Cur_Phase_Calc(&axes,angles,shared!=0,&actual));
        for (int n=0; n<6; ++n) CHECK(NEAR(actual.x[n],phase.x[n]));
    }
    /* 仅用有限输入，分别使共模和差模的 d、q 加减法溢出。 */
    for (int i=0; i<4; ++i) {
        PeDq pair[2]={{0}};
        const float second=i<2 ? FLT_MAX : -FLT_MAX;
        if (i%2) { pair[0].q=FLT_MAX; pair[1].q=second; }
        else { pair[0].d=FLT_MAX; pair[1].d=second; }
        PeAxes keep=axes;
        CHECK(!pe_dual_to_cmdm(pair,&keep));
        for (int j=0;j<4;++j) CHECK(keep.x[j]==axes.x[j]);
        PeAxes wide={{0}};
        wide.x[i%2]=FLT_MAX;
        wide.x[2+i%2]=-second;
        const float zero[2]={0};
        PePhases old={{1,2,3,4,5,6}};
        CHECK(!Cur_Phase_Calc(&wide,zero,false,&old));
        for (int j=0;j<6;++j) CHECK(old.x[j]==j+1);
    }
    return 0;
}

static int transform(void)
{
    CHECK(!internal_transform());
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
    CHECK(pe_dual_to_cmdm(currents,&i) && i.x[0]==-1 && i.x[1]==3 && i.x[2]==2 && i.x[3]==-1);
    CHECK(!pe_dual_to_cmdm(NULL,&i) && !pe_dual_to_cmdm(currents,NULL));
    CHECK(!pe_cmdm_to_dual(NULL,currents) && !pe_cmdm_to_dual(&i,NULL));
    const PeAxes invalid={{NAN,0,0,0}};
    CHECK(!pe_cmdm_to_dual(&invalid,currents) && currents[0].d==-3 && currents[1].q==2);
    CHECK(!pe_phase_to_axes(NULL,angle,&i) && !pe_phase_to_axes(&v,NULL,&i) && !pe_phase_to_axes(&v,angle,NULL));
    CHECK(!pe_axes_to_phase(NULL,angle,&back) && !pe_axes_to_phase(&i,NULL,&back) && !pe_axes_to_phase(&i,angle,NULL));
    const float bad_angle[]={NAN,0};
    CHECK(!pe_phase_to_axes(&v,bad_angle,&i) && !pe_axes_to_phase(&i,bad_angle,&back));
    CHECK(!pe_axes_to_phase(&invalid,angle,&back));
    /* 两个 dq 分量有限，旋转后的相电压可能溢出。 */
    const PeAxes high={{FLT_MAX,FLT_MAX,0,0}};
    const float eighth[]={PE_PI_F/4,0};
    const PePhases keep=back;
    CHECK(!pe_axes_to_phase(&high,eighth,&back) && !memcmp(&back,&keep,sizeof keep));
    v.x[5] = NAN;
    CHECK(!pe_phase_to_axes(&v,angle,&i));
    return 0;
}

static const PeBridge standard = {3,0,{0.1f,0.9f}};
static const PeMachine machine = {0.1f,0.05f,{{0.002f,0.003f,0.001f,0.0015f}},4};

static int modulation(void)
{
    PeBridge b[2] = {standard,standard};
    PePhases v = {{15,0,-15,7.5f,0,-7.5f}};
    float volts[2] = {30,30};
    PeModulation m;
    CHECK(pe_modulate(&v,b,volts,24,&m) && m.limiting==1);
    CHECK(m.span[0]==30 && m.span[1]==15 && NEAR(m.scale[0],0.8) && m.scale[1]==1);
    const double ideal[] = {0.9,0.5,0.1,0.75,0.5,0.25};
    for (int n=0; n<6; ++n) CHECK(NEAR(m.duty.x[n],ideal[n]));
    const PeModulation first=m;
    CHECK(!pe_bridge_valid(NULL));
    CHECK(!pe_modulate(NULL,b,volts,24,&m) && !pe_modulate(&v,NULL,volts,24,&m));
    CHECK(!pe_modulate(&v,b,NULL,24,&m) && !pe_modulate(&v,b,volts,24,NULL));
    /* 两桥单独失配，错误配置不得发布半组结果。 */
    for (int k=0;k<7;++k) {
        PeBridge bad=standard;
        if (k==0) bad.peak=0;
        if (k==1) bad.peak=INFINITY;
        if (k==2) bad.reserve=-1;
        if (k==3) bad.reserve=INFINITY;
        if (k==4) bad.duty.low=-0.1f;
        if (k==5) bad.duty.high=bad.duty.low;
        if (k==6) bad.duty.high=1.1f;
        b[k%2]=bad;
        CHECK(!pe_modulate(&v,b,volts,24,&m) && !memcmp(m.duty.x,first.duty.x,sizeof m.duty.x));
        b[k%2]=standard;
    }
    v.x[0]=45; v.x[2]=-45;
    CHECK(pe_modulate(&v,b,volts,24,&m) && m.limiting==1);
    CHECK(!memcmp(m.duty.x+3,first.duty.x+3,3*sizeof(float)));
    v=(PePhases){{7.5f,0,-7.5f,15,0,-15}};
    CHECK(pe_modulate(&v,b,volts,24,&m) && m.limiting==2);
    for (int i=0;i<6;++i) CHECK(NEAR(m.duty.x[i],ideal[(i+3)%6]));

    /* 同一指令仅交换实测，两座桥的限制位和比例均随之交换。 */
    v=(PePhases){{15,0,-15,15,0,-15}};
    for (int j=0;j<2;++j) {
        volts[j]=30; volts[1-j]=48;
        CHECK(pe_modulate(&v,b,volts,24,&m) && m.limiting==(1U<<j));
        CHECK(NEAR(m.scale[j],0.8) && m.scale[1-j]==1);
        CHECK(NEAR(m.duty.x[3*j],0.9) && NEAR(m.duty.x[3*j+2],0.1));
        CHECK(m.duty.x[3*(1-j)]==0.8125f && m.duty.x[3*(1-j)+2]==0.1875f);
    }
    volts[0]=30; volts[1]=48;
    v.x[3]=32; v.x[5]=-32;
    CHECK(pe_modulate(&v,b,volts,24,&m) && m.limiting==3);
    CHECK(NEAR(m.scale[0],0.8) && NEAR(m.scale[1],0.6));
    v=(PePhases){{6,0,-6,6,0,-6}};
    const float input[]={0,9,18,23,nextafterf(24,0),24,nextafterf(24,INFINITY),30};
    for (unsigned i=0;i<sizeof input/sizeof input[0];++i) {
        volts[0]=input[i];
        CHECK(pe_modulate(&v,b,volts,24,&m) && !m.limiting);
        CHECK(volts[0]==input[i] && m.duty.x[3]==0.625f && m.duty.x[5]==0.375f);
        CHECK(NEAR(m.duty.x[0],0.5+6.0/fmax(24,input[i])));
        CHECK(NEAR(m.duty.x[2],0.5-6.0/fmax(24,input[i])));
    }
    const float edgeV[]={23,24,24.5f,25,60};
    const double top[]={0.75,0.75,0.744897959,0.74,0.6};
    for (int j=0;j<2;++j) for (int i=0;i<5;++i) {
        volts[j]=edgeV[i]; volts[1-j]=48;
        CHECK(pe_modulate(&v,b,volts,24,&m) && m.limiting==0);
        CHECK(NEAR(m.duty.x[3*j],top[i]) && NEAR(m.duty.x[3*j+2],1-top[i]));
        CHECK(m.duty.x[3*(1-j)]==0.625f && m.duty.x[3*(1-j)+2]==0.375f);
    }
    volts[0]=volts[1]=10;
    v=(PePhases){{6,0,-6,3,0,-3}};
    CHECK(pe_modulate(&v,b,volts,24,&m) && !m.limiting);
    CHECK(m.duty.x[0]==0.75f && m.duty.x[2]==0.25f && m.duty.x[3]==0.625f && m.duty.x[5]==0.375f);
    volts[1]=5;
    v=(PePhases){{3,0,-3,3,0,-3}};
    CHECK(pe_modulate(&v,b,volts,24,&m) && !m.limiting);
    CHECK(m.duty.x[0]==0.625f && m.duty.x[2]==0.375f && !memcmp(m.duty.x,m.duty.x+3,3*sizeof(float)));
    v=(PePhases){{6,0,-6,6,0,-6}};
    volts[0]=48; volts[1]=30;
    CHECK(pe_modulate(&v,b,volts,24,&m) && m.duty.x[0]==0.625f && NEAR(m.duty.x[3],0.7));
    CHECK(!pe_modulate(&v,b,NULL,24,&m) && !pe_modulate(&v,b,volts,0,&m));
    CHECK(!pe_modulate(&v,b,volts,NAN,&m) && !pe_modulate(&v,b,volts,INFINITY,&m));
    volts[1]=NAN;
    CHECK(!pe_modulate(&v,b,volts,24,&m));
    volts[1]=30;
    v=(PePhases){{3,0,-3,15,0,-15}};
    CHECK(pe_modulate(&v,b,volts,24,&m) && m.limiting==2 && m.corrected);
    CHECK(m.duty.x[0]==0.5625f && m.duty.x[5]==0.1f && m.scale[0]==1);
    PeModulation saved;
    memcpy(&saved,&m,sizeof m);
    v.x[0]=FLT_MAX;
    CHECK(!pe_modulate(&v,b,volts,24,&m) && !memcmp(&m,&saved,sizeof m));
    v.x[0]=3;
    v.x[5]=NAN;
    CHECK(!pe_modulate(&v,b,volts,24,&m) && !memcmp(&m,&saved,sizeof m));
    v=(PePhases){{0}};
    const float edge=FLT_MAX*0.5f;
    for (int j=0;j<3;++j) v.x[j]=edge;
    CHECK(pe_modulate(&v,b,volts,24,&m) && m.scale[0]==1 && m.duty.x[0]==0.5f);
    v.x[2]=nextafterf(edge,INFINITY);
    CHECK(!pe_modulate(&v,b,volts,24,&m));
    v.x[2]=FLT_MAX;
    CHECK(!pe_modulate(&v,b,volts,24,&m));
    v.x[2]=NAN;
    CHECK(!pe_modulate(&v,b,volts,24,&m));
    /* 非对称窗口上端的单精度舍入应修正到界内。 */
    b[0].duty=(PeRange){0.14f,0.91f};
    v=(PePhases){{25,0,-25,0,0,0}};
    CHECK(pe_modulate(&v,b,volts,24,&m) && m.limiting==1 && m.corrected);
    CHECK(m.duty.x[0]==0.91f && m.duty.x[2]>=0.14f && m.duty.x[3]==0.5f);
    b[0].duty=(PeRange){0.2f,0.7f};
    v=(PePhases){{0}};
    CHECK(pe_modulate(&v,b,volts,24,&m) && !m.limiting && !m.corrected);
    CHECK(m.duty.x[0]==0.45f && m.duty.x[5]==0.5f);
    v=(PePhases){{21,0,-21,0,0,0}};
    CHECK(pe_modulate(&v,b,volts,24,&m) && m.limiting==1);
    CHECK(m.duty.x[0]==0.7f && m.duty.x[1]==0.45f && m.duty.x[2]==0.2f);
    /* 异母线、异区间、异中心，UVW 用自己的增益。 */
    b[0].duty=(PeRange){0.125f,0.875f};
    b[1].duty=(PeRange){0.375f,0.875f};
    volts[0]=32; volts[1]=64;
    v=(PePhases){{24,0,-24,1,5,9}};
    CHECK(pe_modulate(&v,b,volts,24,&m) && m.scale[0]==0.5f && m.limiting==1 && !m.corrected);
    const float expected[]={0.875f,0.5f,0.125f,0.5625f,0.625f,0.6875f};
    for (int n=0; n<6; ++n) CHECK(m.duty.x[n]==expected[n]);
    const float edge12[]={nextafterf(12,0),12,nextafterf(12,INFINITY)};
    for (int i=0;i<3;++i) {
        v.x[0]=edge12[i]; v.x[2]=-edge12[i];
        CHECK(pe_modulate(&v,b,volts,24,&m) && m.limiting==(i==2));
    }
    /* 比例下溢、限幅与非限幅倒数溢出，失败不发布。 */
    b[0].duty=(PeRange){0,FLT_MIN};
    v=(PePhases){{FLT_MAX/2,0,0,0,0,0}};
    CHECK(!pe_modulate(&v,b,volts,24,&m));
    const float tiny=nextafterf(0,1);
    b[0]=standard; volts[0]=tiny;
    v.x[0]=tiny*2;
    CHECK(!pe_modulate(&v,b,volts,tiny,&m));
    v.x[0]=0;
    CHECK(!pe_modulate(&v,b,volts,tiny,&m));

    /* 极大母线对应次正规倒数。分别检查未限幅及限幅路径的有限输出。 */
    volts[0]=FLT_MAX;
    v=(PePhases){{FLT_MAX/4,0,-FLT_MAX/4,0,0,0}};
    CHECK(pe_modulate(&v,b,volts,24,&m) && !m.limiting && m.scale[0]==1);
    CHECK(NEAR(m.duty.x[0],0.75f) && NEAR(m.duty.x[2],0.25f));
    v.x[0]=edge;
    v.x[2]=-edge;
    CHECK(pe_modulate(&v,b,volts,24,&m) && m.limiting==1 && m.scale[0]>0);
    CHECK(NEAR(m.duty.x[0],standard.duty.high) && NEAR(m.duty.x[2],standard.duty.low));
    return 0;
}

/* 固定单精度舍入向量，分别检查 24 V 下限、跨度饱和和有限端点修正。 */
static int modulation_division(void)
{
    const float bus[]={9,26,300,3,23,30,30};
    const float amp[]={4,11,155,3,21,15,6};
    const float last[]={0.333333313f,0.100000024f,0.100000024f,0.375f,
                        0.100000024f,0.1f,0.299999982f};
    const unsigned limited[]={0,1,1,0,1,1,0};
    PeBridge b[2]={standard,standard};
    for (int i=0;i<7;++i) {
        const float volts[]={bus[i],48};
        b[0].duty=i==3 ? (PeRange){0.15f,0.85f} : standard.duty;
        const PePhases v={{amp[i],0,-amp[i],0,0,0}};
        PeModulation m;
        CHECK(pe_modulate(&v,b,volts,24,&m));
        CHECK(m.limiting==limited[i] && m.corrected==(i==5));
        CHECK(m.duty.x[2]==last[i] && m.duty.x[1]==0.5f);
        CHECK(NEAR(m.scale[0],limited[i] ? 0.8*fmax(24,bus[i])/(2*amp[i]) : 1));
        CHECK(m.scale[1]==1 && m.span[1]==0);
        for (int k=3;k<6;++k) CHECK(m.duty.x[k]==0.5f);
    }
    return 0;
}

static int current(void)
{
    PeAxes ff, zero = {{0}}, fb = {{-1,2,1,-2}};
    CHECK(pe_decouple(&machine,fb,100,&ff));
    const float ref[] = {-0.6f,4.8f,0.3f,0.1f};
    for (int n = 0; n < 4; ++n) CHECK(NEAR(ff.x[n],ref[n]));
    CHECK(!pe_decouple(&machine,fb,100,NULL) && !pe_decouple(NULL,fb,100,&ff));
    CHECK(!pe_decouple(&machine,fb,NAN,&ff));
    PeMachine extreme=machine;
    extreme.inductance.x[PE_MQ]=FLT_MAX;
    CHECK(!pe_decouple(&extreme,fb,100,&ff));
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
    /* 已构建组直调，区分比例原值、轴限幅、解耦后命令和积分候选。 */
    const PeAxes actual={{-1,2,1,-2}}, initial={{4,-0.5f,1,0}};
    const double raw[4]={6,-4.5,-1,4}, cmd[4]={4.4,0.3,-0.7,4.1}, next[4]={4,-0.9,0.8,0.4};
    CHECK(pe_current_prepared(&machine,&g,&zero,&actual,100,&initial,&candidate));
    CHECK(candidate.limited==1);
    for (int j=0;j<4;++j) {
        CHECK(NEAR(candidate.raw.x[j],raw[j]) && NEAR(candidate.next.x[j],next[j]));
        CHECK(NEAR(candidate.feedforward.x[j],ref[j]) && NEAR(candidate.voltage.x[j],cmd[j]));
    }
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
    CHECK(!pe_current_step_ref(&machine,NULL,&zero,&fb,0,&zero,&candidate));
    CHECK(!pe_current_step_ref(&machine,&g,NULL,&fb,0,&zero,&candidate));
    CHECK(!pe_current_step_ref(&machine,&g,&zero,&fb,0,NULL,&candidate));
    CHECK(!pe_current_step_ref(&machine,&g,&zero,&fb,0,&zero,NULL));
    CHECK(!memcmp(before,&candidate,sizeof candidate));
    for (int k=0;k<18;++k) {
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
        if (k==9) bad.ki_ts.x[0]=-1;
        if (k==10) bad.kp.x[1]=NAN;
        if (k==11) motor.pairs=0;
        if (k==12) motor.flux=0;
        if (k==13) motor.flux=INFINITY;
        if (k==14) motor.resistance=0;
        if (k==15) motor.resistance=NAN;
        if (k==16) motor.inductance.x[0]=0;
        if (k==17) motor.inductance.x[1]=INFINITY;
        CHECK(!pe_current_step_ref(&motor,&bad,&zero,&fb,omega,&old,&candidate));
        CHECK(!memcmp(before,&candidate,sizeof candidate));
    }
    /* 有限的轴命令与前馈单独可表示，只有相加才溢出。 */
    PeMachine high=machine;
    PeCurrentGains wide=g;
    PeAxes demand={{0,1,0,0}};
    high.flux=2;
    wide.kp.x[1]=FLT_MAX*0.75f;
    wide.voltage[1].high=FLT_MAX;
    CHECK(!pe_current_step_ref(&high,&wide,&demand,&zero,FLT_MAX/4,&zero,&candidate));
    CHECK(!memcmp(before,&candidate,sizeof candidate));
    g.decouple=false;
    zero.x[3]=0.5f;
    CHECK(pe_current_step_ref(&machine,&g,&zero,&fb,0,&zero,&candidate));
    CHECK(candidate.raw.x[3]==5.5f && candidate.voltage.x[3]==5 && candidate.limited==8);
    for (int j=0;j<4;++j) CHECK(candidate.feedforward.x[j]==0);
    return 0;
}

static int allocation_edges(void)
{
    const PeSearch valid={.torque={-3,3},.min_d=-3,.min_factor=0.01f,
        .count=1,.weakening_start=1,.derate=true};
    PeSearch s=valid;
    PeMachine m=machine;
    PeBridge b[2]={standard,standard};
    float u[2]={48,48}, factor=7;
    PePoint p={.estimate=7};
    CHECK(!pe_search_valid(NULL));
    const PeHarmonic h={1,1,0};
    for (int k=0;k<14;++k) {
        PeSearch invalid=valid;
        if (k>=9) {
            invalid.harmonic_count=1;
            invalid.harmonic_speed=1;
            invalid.harmonics[0]=h;
        }
        switch (k) {
        case 0: invalid.torque.low=1; break;
        case 1: invalid.min_d=1; break;
        case 2: invalid.min_d=-INFINITY; break;
        case 3: invalid.min_factor=0; break;
        case 4: invalid.min_factor=INFINITY; break;
        case 5: invalid.count=0; break;
        case 6: invalid.weakening_start=0; break;
        case 7: invalid.weakening_start=2; break;
        case 8: invalid.count=2; invalid.points[1]=1; break;
        case 9: invalid.harmonic_speed=0; break;
        case 10: invalid.harmonic_speed=INFINITY; break;
        case 11: invalid.harmonics[0].order=0; break;
        case 12: invalid.harmonics[0].amplitude=INFINITY; break;
        default: invalid.harmonics[0].phase=NAN; break;
        }
        CHECK(!pe_search_valid(&invalid));
    }
    CHECK(!pe_current_command(&m,&s,b,u,0,0,0,NULL,NULL));
    CHECK(!pe_current_command(&m,NULL,b,u,0,0,0,NULL,&p));
    CHECK(!pe_current_command(&m,&s,NULL,u,0,0,0,NULL,&p));
    CHECK(!pe_current_command(&m,&s,b,NULL,0,0,0,NULL,&p));
    CHECK(!pe_current_command(&m,&s,b,u,NAN,0,0,NULL,&p));
    CHECK(!pe_current_command(NULL,&s,b,u,0,0,0,NULL,&p));
    const PeRange limits[]={{-1,-0.1f},{-1,4},{-1,1}};
    for (int k=0;k<3;++k)
        CHECK(!pe_current_command_in_range(&m,&s,limits[k],b,u,0,0,-2,NULL,&p));
    m.flux=FLT_MAX;
    CHECK(!PeSearch_Bind(&m,&s,&factor) && factor==7);
    CHECK(!pe_current_command(&m,&s,b,u,0,0,0,NULL,&p));
    m.flux=0.0001f;
    PeDq direct={0,-2};
    CHECK(!pe_current_command(&m,&s,b,u,0,0,0,NULL,&p));
    CHECK(!pe_current_command(&m,&s,b,u,0,0,0,&direct,&p));
    m=machine;
    CHECK(!pe_current_command_in_range(&m,&s,limits[2],b,u,0,0,0,&direct,&p));
    direct.d=-4;
    CHECK(!pe_current_command(&m,&s,b,u,0,0,0,&direct,&p));
    s.count=2; s.points[1]=direct.d=-2;
    m.inductance.x[PE_MQ]=FLT_MAX;
    CHECK(!pe_current_command(&m,&s,b,u,0,0,0,NULL,&p));
    CHECK(!pe_current_command(&m,&s,b,u,0,0,0,&direct,&p));
    m=machine; s=valid;
    b[1].peak=0;
    CHECK(!pe_current_command(&m,&s,b,u,0,0,0,NULL,&p));
    b[1].peak=1e19f;
    CHECK(!pe_current_command(&m,&s,b,u,0,0,0,NULL,&p));
    b[1]=standard; u[1]=1e19f;
    CHECK(!pe_current_command(&m,&s,b,u,0,0,0,NULL,&p));
    u[1]=48; s.torque.high=FLT_MAX;
    CHECK(!pe_current_command(&m,&s,b,u,0,0,FLT_MAX,NULL,&p) && p.estimate==7);

    /* 电压圆无交点、退化阻抗及仅有反向交点。 */
    s=valid; b[0].peak=1;
    CHECK(!pe_current_command(&m,&s,b,u,FLT_MAX,0,1,NULL,&p));
    CHECK(!pe_current_command(&m,&s,b,u,2000,0,1,NULL,&p));
    m.resistance=1e-22f;
    CHECK(!pe_current_command(&m,&s,b,u,0,0,1,NULL,&p));
    m.resistance=1; m.inductance.x[PE_MQ]=0.00001f;
    CHECK(!pe_current_command(&m,&s,b,u,1000,0,1,NULL,&p));
    m=machine; s.count=2; s.points[1]=-2;
    CHECK(pe_current_command(&m,&s,b,u,0,0,0.3f,NULL,&p) && !p.derated);
    s.points[1]=-1;
    CHECK(pe_current_command(&m,&s,b,u,0,0,0.3f,NULL,&p) && p.current.x[PE_MD]==0);
    s=valid; b[0]=b[1]=(PeBridge){4,0,{0,1}};
    u[0]=u[1]=1.732050895690918f;
    m.resistance=1.05f;
    CHECK(pe_current_command(&m,&s,b,u,0,0,-1.2f,NULL,&p) && p.derated);
    CHECK(p.current.x[PE_MQ]==-0.9523810148239136f);
    /* 解析解在端点、相邻浮点数及区间退化时分别复核。 */
    m.pairs=1; m.flux=1.0f/3; m.inductance.x[PE_MQ]=m.inductance.x[PE_MD];
    m.resistance=0.359f;
    const float edge=2.785515546798706f;
    CHECK(pe_current_command(&m,&s,b,u,0,0,edge,NULL,&p) && p.derated);
    CHECK(p.current.x[PE_MQ]==nextafterf(edge,0));
    m.resistance=1.179f; u[0]=u[1]=0.1f;
    CHECK(!pe_current_command(&m,&s,b,u,0,0,1,NULL,&p));
    s.count=2; s.points[1]=-1;
    m.resistance=1e-18f; u[0]=u[1]=1e-20f;
    CHECK(pe_current_command(&m,&s,b,u,0,0,0.5f,NULL,&p) && p.derated && !p.current.x[PE_MD]);

    s=valid; m=machine; u[0]=u[1]=48;
    s.harmonic_count=1; s.harmonics[0]=h; s.harmonic_speed=1;
    direct=(PeDq){0,1};
    CHECK(pe_current_command(&m,&s,b,u,0,0,0,&direct,&p) && !p.current.x[PE_DD]);
    CHECK(!pe_current_command(&m,&s,b,u,2,0,0,NULL,&p));
    s.min_d=-0.5f;
    CHECK(pe_current_command(&m,&s,b,u,0,0,0,NULL,&p) && p.injection_removed);
    s.min_d=-3; s.torque.low=0; s.harmonics[0].phase=PE_PI_F/4;
    CHECK(pe_current_command(&m,&s,b,u,0,0,0,NULL,&p) && p.injection_removed);
    s.harmonics[0].amplitude=1e22f;
    CHECK(!pe_current_command(&m,&s,b,u,0,0,0,NULL,&p));
    s.harmonic_count=2;
    s.harmonics[0]=s.harmonics[1]=(PeHarmonic){1,FLT_MAX,0};
    CHECK(!pe_current_command(&m,&s,b,u,0,0,0,NULL,&p));
    return 0;
}
static int allocation(void)
{
    PeMachine m = machine;
    PeBridge b[2] = {standard,standard};
    float volts[2] = {48,48};
    PeSearch s = {0};
    s.torque = (PeRange){-3,3};
    s.min_d = -3; s.min_factor = 0.01f; s.count = s.weakening_start = 1;
    PePoint p;
    /* 独立核算两组磁阻转矩，变换 d、q 符号并保留差模。 */
    for (int n=-1; n<=1; ++n) {
        const PeAxes i={{-2,(float)n,1,-2}};
        CHECK(NEAR(pe_torque_estimate(&m,i),0.624*n+0.012));
        CHECK(isnan(pe_torque_estimate(NULL,i)));
    }
    PeSearch table=s;
    table.count=2;
    table.points[1]=-2;
    float first=-1;
    CHECK(PeSearch_Bind(&m,&table,&first) && NEAR(first,0.6));
    PeMachine salient=m;
    salient.inductance.x[PE_MD]=0.03f;
    first=-1;
    CHECK(!PeSearch_Bind(&salient,&table,&first) && first==-1);
    /* 重复首点不会改变最优点。核对可行、投影和禁止降额三种结果。 */
    for (int n=-5;n<=5;++n) {
        PeSearch one=s;
        one.derate=n>=0;
        PeSearch two=one;
        two.count=2;
        PePoint a,z;
        const float request=0.6f*n;
        const bool ok=pe_current_command(&m,&one,b,volts,0,0,request,NULL,&a);
        CHECK(pe_current_command(&m,&two,b,volts,0,0,request,NULL,&z)==ok);
        if (ok) {
            CHECK(!memcmp(&a.current,&z.current,sizeof a.current) && a.estimate==z.estimate);
            CHECK(a.factor==z.factor && a.derated==z.derated && !a.weakening && !z.weakening);
        }
    }
    /* 表可非单调。最小 d 在中间，必须在取首个可行点以前淘汰坏组合。 */
    s.count=3;
    s.points[1]=-2;
    s.points[2]=-0.25f;
    m.inductance.x[PE_MD]=0.03f;
    CHECK(pe_search_valid(&s) && !pe_current_command(&m,&s,b,volts,0,0,0,NULL,&p));
    CHECK(!pe_current_command_in_range(&m,&s,(PeRange){-1,1},b,volts,0,0,0,NULL,&p));
    m=machine;
    CHECK(pe_current_command(&m,&s,b,volts,0,0,0,NULL,&p));
    s.count=1;
    s.points[1]=s.points[2]=0;
    /* 先回绕输入角会错误地放过超过 128 周的谐波新角。 */
    PeSearch harmonic=s;
    harmonic.harmonic_count=1;
    harmonic.harmonic_speed=100;
    harmonic.harmonics[0]=(PeHarmonic){2,0.25f,0};
    CHECK(pe_current_command(&m,&harmonic,b,volts,0,PE_TAU_F,0,NULL,&p));
    CHECK(NEAR(p.current.x[PE_DD],0.25) && NEAR(p.current.x[PE_DQ],0));
    CHECK(!pe_current_command(&m,&harmonic,b,volts,0,65*PE_TAU_F,0,NULL,&p));
    CHECK(!pe_current_command(&m,&s,b,volts,0,INFINITY,0,NULL,&p));
    PeSearch full=s;
    full.count=full.weakening_start=PE_MAX_POINTS;
    full.harmonic_count=PE_MAX_HARMONICS;
    full.harmonic_speed=100;
    for (int i=0;i<PE_MAX_HARMONICS;++i) full.harmonics[i].order=6;
    CHECK(pe_current_command(&m,&full,b,volts,0,0,1.2f,NULL,&p) && NEAR(p.estimate,1.2));
    ++full.count;
    CHECK(!pe_current_command(&m,&full,b,volts,0,0,1.2f,NULL,&p));
    --full.count;
    ++full.harmonic_count;
    CHECK(!pe_current_command(&m,&full,b,volts,0,0,1.2f,NULL,&p));
    --full.harmonic_count;
    full.points[0]=1;
    CHECK(!pe_current_command(&m,&full,b,volts,0,0,1.2f,NULL,&p));
    full.points[0]=0;
    full.harmonics[3].amplitude=NAN;
    CHECK(!pe_current_command(&m,&full,b,volts,0,0,1.2f,NULL,&p));
    const PeRange narrow = {-1,1};
    const PeDq outside = {0,2};
    CHECK(!pe_current_command_in_range(&m,&s,narrow,b,volts,0,0,1.2f,NULL,&p));
    CHECK(!pe_current_command_in_range(&m,&s,narrow,b,volts,0,0,0,&outside,&p));
    CHECK(!pe_current_command_in_range(&m,&s,(PeRange){-4,3},b,volts,0,0,0,NULL,&p));
    CHECK(!pe_current_command_in_range(&m,&s,(PeRange){1,2},b,volts,0,0,1,NULL,&p));
    CHECK(pe_current_command_in_range(&m,&s,narrow,b,volts,0,0,-0.6f,NULL,&p));
    CHECK(s.torque.low==-3 && s.torque.high==3 && NEAR(p.estimate,-0.6));
    for (int n = -1; n <= 1; ++n) {
        CHECK(pe_current_command(&m,&s,b,volts,0,0,1.2f*n,NULL,&p));
        CHECK(NEAR(p.current.x[1],2*n) && NEAR(p.estimate,1.2*n));
    }
    b[1].peak = 1.5f;
    CHECK(!pe_current_command(&m,&s,b,volts,0,0,1.2f,NULL,&p));
    s.derate = true;
    CHECK(pe_current_command(&m,&s,b,volts,0,0,1.2f,NULL,&p) && p.derated && NEAR(p.estimate,0.9));
    PeDq direct = {0,2};
    CHECK(!pe_current_command(&m,&s,b,volts,0,0,0,&direct,&p));
    /* 两桥电压半径均恰为 1 V。第二组的首根回代超界一格。 */
    volts[0]=volts[1]=1.732050895690918f;
    b[0]=b[1]=(PeBridge){2,0,{0,1}};
    m.resistance=1;
    CHECK(pe_current_command(&m,&s,b,volts,0,0,1.2f,NULL,&p) && p.derated &&
          p.current.x[PE_MQ]==1);
    m.resistance=1.05f;
    CHECK(pe_current_command(&m,&s,b,volts,0,0,1.2f,NULL,&p) && p.derated &&
          p.current.x[PE_MQ]==0.9523810148239136f);
    m=machine;
    b[0]=b[1]=standard; volts[0]=volts[1]=48; s.derate=false;
    s.count = s.weakening_start = 2; s.points[1] = -0.5f;
    m.inductance.x[0] = 0.005f; m.inductance.x[1] = 0.015f;
    CHECK(pe_current_command(&m,&s,b,volts,0,0,1.2f,NULL,&p));
    CHECK(p.current.x[0]==-0.5f && NEAR(p.current.x[1],20.0/11));
    s.weakening_start = 1; s.points[1] = -1;
    m.inductance.x[0] = m.inductance.x[1] = 0.01f;
    volts[0] = volts[1] = 5*1.7320508f/0.8f;
    CHECK(pe_current_command(&m,&s,b,volts,100,0,1.2f,NULL,&p) && p.weakening && p.current.x[0]==-1);
    volts[0] = volts[1] = 6*1.7320508f/0.8f;
    CHECK(pe_current_command(&m,&s,b,volts,100,0,1.2f,NULL,&p) && !p.weakening);
    s.harmonic_count = 1; s.harmonic_speed = 200;
    s.harmonics[0] = (PeHarmonic){2,0.2f,0};
    /* 正的差模附加转矩仅越过本拍上限，保留基波并撤销注入。 */
    m.inductance.x[PE_DD] = 0.01f;
    const PeRange at_limit = {-3,1.2f};
    CHECK(pe_current_command_in_range(&m,&s,at_limit,b,volts,0,PE_PI_F/8,1.2f,NULL,&p));
    CHECK(p.injection_removed && p.current.x[PE_DD]==0 && p.current.x[PE_DQ]==0);
    CHECK(pe_current_command(&m,&s,b,volts,0,PE_PI_F/8,1.2f,NULL,&p) && p.estimate>1.2f);
    CHECK(pe_current_command(&m,&s,b,volts,0,0,1.2f,NULL,&p) && NEAR(p.current.x[2],0.2));
    CHECK(pe_current_command(&m,&s,b,volts,0,PE_PI_F/4,1.2f,NULL,&p) && NEAR(p.current.x[3],0.2));
    b[1].peak = 2.1f;
    CHECK(pe_current_command(&m,&s,b,volts,0,PE_PI_F/4,1.2f,NULL,&p) && p.injection_removed);
    CHECK(!allocation_edges());
    return 0;
}

int Test_Case_Step(const char *Case_Name)
{
#if PE_UNIT_TEST
    if (!strcmp(Case_Name, "phase_coefficients")) return phase_coefficients();
#endif
    if (!strcmp(Case_Name, "diagnostic")) return diagnostic();
    if (!strcmp(Case_Name, "signal")) return signal();
    if (!strcmp(Case_Name, "transform")) return transform();
    if (!strcmp(Case_Name, "modulation")) return modulation();
    if (!strcmp(Case_Name, "modulation_division")) return modulation_division();
    if (!strcmp(Case_Name, "current")) return current();
    if (!strcmp(Case_Name, "allocation")) return allocation();
    return 2;
}
