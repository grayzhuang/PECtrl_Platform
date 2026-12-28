/* SPDX-License-Identifier: Apache-2.0 */
#include "Test_Intf.h"
#include "DTP_Ctrl_Internal.h"
#include "Flt_Diag.h"
#include "Flt_Diag_Internal.h"
#include "PI_Reg.h"
#include <float.h>

#if PE_UNIT_TEST
static int Test_Phs_Coefficients(void)
{
    /* 两台电机，各扫一整周、两个时刻和正反向码差。 */
    for (int Np=4; Np<=5; ++Np) {
        for (int k=0; k<4096; ++k) {
            const float Now=k*(PE_TAU_F/4096);
            for (int Step=-20; Step<=20; ++Step) {
                const float Old=((k-Step+4096)%4096)*(PE_TAU_F/4096);
                float Delta=Now-Old;
                if (Delta>PE_PI_F) Delta-=PE_TAU_F;
                if (Delta< -PE_PI_F) Delta+=PE_TAU_F;
                for (int Time=-50; Time<=150; Time+=200) {
                    const float Y=Ang_Wrap(Now*Np)+Delta/(100*1e-6f)*Np*(Time*1e-6f);
                    const float A[2]={Ang_Wrap(Y),Ang_Wrap(Y-PE_PI_DIV_6_F)};
                    Struct_Rotation Shared[2], Independent[2];
                    UT_Phs_Trig(A,true,Shared);
                    UT_Phs_Trig(A,false,Independent);
                    CHECK(Shared[0].Cos==cosf(A[0]) && Shared[0].Sin==sinf(A[0]));
                    CHECK(Independent[1].Cos==cosf(A[1]) && Independent[1].Sin==sinf(A[1]));
                    CHECK(fabsf(Shared[1].Cos-Independent[1].Cos)<=1e-6f);
                    CHECK(fabsf(Shared[1].Sin-Independent[1].Sin)<=1e-6f);
                }
            }
        }
    }
    return 0;
}
#endif

static int Test_Diag(void)
{
    CHECK(Flt_High(380,380,300).is_Trip && Flt_High(300,380,300).is_Healthy);
    Struct_Flt_Judge Judge = Flt_High(350,380,300);
    CHECK(Judge.is_Valid && !Judge.is_Trip && !Judge.is_Healthy);
    CHECK(!Flt_High(NAN,380,300).is_Valid && !Flt_High(1,2,2).is_Valid);
    CHECK(Flt_Low(0,1,2).is_Trip && Flt_Low(2,1,2).is_Healthy);
    CHECK(!Flt_Low(0,2,1).is_Valid);
    Struct_Flt_Window Window = {0.6f,0.8f,2.6f,2.8f,true,false};
    CHECK(Flt_Window(0.6f,&Window).is_Low && !Flt_Window(2.8f,&Window).is_High);
    CHECK(Flt_Window(0.8f,&Window).Judge.is_Healthy && Flt_Window(2.6f,&Window).Judge.is_Healthy);
    CHECK(Flt_Window(2.9f,&Window).is_High && !Flt_Window(NAN,&Window).Judge.is_Valid);
    Window.Release_Low = 2.7f;
    CHECK(!Flt_Window(2,&Window).Judge.is_Valid);
    CHECK(!Flt_Timeout(49,40,10) && Flt_Timeout(50,40,10) && Flt_Timeout(0,0,0));
    CHECK(!Flt_Timeout(1,UINT32_MAX-1,4) && Flt_Timeout(2,UINT32_MAX-1,4));
    for (int i = 0; i < 16; ++i)
        CHECK(Flt_Latch(i&1,i&2,i&4,i&8) == ((i&2) || ((i&1) && (i&12)!=12)));

    /* 回绕处由独立期望核对两种入口，保持和断样均不提供新的连续时间。 */
    const Struct_Flt_Evidence Samples[] = {
        {PE_NEW,UINT32_MAX-99,true,false,true,true,false,false},
        {PE_HOLD,0,true,false,true,true,false,false},
        {PE_NEW,100,true,false,true,true,false,false},
        {PE_BREAK,200,false,false,true,true,false,false},
        {PE_NEW,300,false,true,true,true,false,false},
        {PE_NEW,500,false,true,true,true,false,false},
        {PE_BREAK,600,false,false,true,true,false,true}
    };
    const Enum_Flt_Timer e_Direction[] = {PE_TIMER_ON,PE_TIMER_ON,PE_TIMER_IDLE,PE_TIMER_IDLE,
                                 PE_TIMER_OFF,PE_TIMER_IDLE,PE_TIMER_IDLE};
    CHECK(!Flt_Confirm_Step(NULL,Samples[0],200,200));
    for (int Path=0;Path<2;++Path) {
        Struct_Flt_Confirm Result={0};
        for (int N=0;N<7;++N) {
            const bool is_OK = Path ? Flt_Prot_Step(&Result,&Samples[N],200,200) :
                                   Flt_Confirm_Step(&Result,Samples[N],200,200);
            CHECK(is_OK==(N!=3 && N!=6) && Result.e_Timer==e_Direction[N]);
            CHECK(Result.Start==(N<4 ? UINT32_MAX-99 : 300U));
            CHECK(Result.is_Confirm==((N>=2 && N<=4) || N==6) && Result.is_Release_OK==(N==5));
        }
    }
    Struct_Flt_Confirm State_S = {0};
    const float Phs[] = {7,12,13,12,8,7,7,7,7};
    bool is_Latched = false;
    for (uint32_t N = 0; N < 9; ++N) {
        Struct_Flt_Evidence In = {PE_NEW,N*100,Phs[N]>=12,Phs[N]<8,true,true,false,false};
        CHECK(Flt_Confirm_Step(&State_S,In,200,200));
        is_Latched = Flt_Latch(is_Latched,State_S.is_Confirm,State_S.is_Release_OK,N==8);
        CHECK(State_S.is_Confirm == (N>=3 && N<=6) && is_Latched == (N>=3 && N<=7));
        CHECK(State_S.is_Release_OK == (N>=7));
    }
    Struct_Flt_Evidence In = {PE_NEW,0,true,false,true,true,false,false};
    CHECK(Flt_Confirm_Step(&State_S,In,200,200) && !State_S.is_Confirm);
    In.Tick = 200;
    In.e_Kind = PE_HOLD;
    CHECK(Flt_Confirm_Step(&State_S,In,200,200) && !State_S.is_Confirm);
    In.e_Kind = PE_NEW;
    In.is_Gap_Pre = true;
    CHECK(Flt_Confirm_Step(&State_S,In,200,200) && State_S.Start==200 && !State_S.is_Confirm);
    In.e_Kind = PE_BREAK;
    CHECK(!Flt_Confirm_Step(&State_S,In,200,200) && State_S.e_Timer==PE_TIMER_IDLE);
    In.is_Force_Trip = true;
    CHECK(!Flt_Confirm_Step(&State_S,In,200,200) && State_S.is_Confirm && !State_S.is_Release_OK);
    CHECK(!Flt_High(0,NAN,0).is_Valid && !Flt_High(0,1,NAN).is_Valid);
    CHECK(!Flt_Window(0,NULL).Judge.is_Valid);
    const Struct_Flt_Window Bad[]={{NAN,1,2,3,false,false},{0,1,2,NAN,false,false},
                          {1,1,2,3,false,false},{0,1,2,2,false,false}};
    for (unsigned i=0;i<sizeof Bad/sizeof *Bad;++i)
        CHECK(!Flt_Window(1,&Bad[i]).Judge.is_Valid);
    Window=(Struct_Flt_Window){0,1,2,3,false,true};
    CHECK(!Flt_Window(0,&Window).is_Low && Flt_Window(3,&Window).is_High);
    /* 启动两种计时，撤掉相应许可，再给新证据。 */
    for (int Trip=0;Trip<=1;++Trip) {
        Struct_Flt_Confirm State={0};
        Struct_Flt_Evidence Trip_Evidence={PE_NEW,1,Trip!=0,!Trip,true,true,false,false};
        CHECK(Flt_Confirm_Step(&State,Trip_Evidence,10,10));
        CHECK(State.e_Timer==(Trip?PE_TIMER_ON:PE_TIMER_OFF));
        Trip_Evidence.e_Kind=PE_HOLD; Trip_Evidence.is_Detect=!Trip; Trip_Evidence.is_Recover=Trip!=0;
        CHECK(Flt_Confirm_Step(&State,Trip_Evidence,10,10) && State.e_Timer==PE_TIMER_IDLE);
        Trip_Evidence.e_Kind=PE_NEW; Trip_Evidence.Tick=11;
        CHECK(Flt_Confirm_Step(&State,Trip_Evidence,10,10) && State.e_Timer==PE_TIMER_IDLE);
        CHECK(!State.is_Confirm && !State.is_Release_OK);
        Trip_Evidence.is_Trip=Trip_Evidence.is_Healthy=true;
        CHECK(!Flt_Confirm_Step(&State,Trip_Evidence,10,10) && !State.is_Release_OK);
    }
    return 0;
}

static int Test_Signal(void)
{
    /* 用双精度公式独立求值，最后一次舍入到单精度。 */
    const double PI = acos(-1.0);
    const struct { float Value; double Expected; } Constants[] = {
        {PE_PI_F,PI}, {PE_TAU_F,2*PI}, {PE_PI_DIV_6_F,PI/6}, {PE_RAD_S_TO_RPM_F,30/PI},
        {PE_INV_3_F,1.0/3}, {PE_TWO_DIV_3_F,2.0/3}, {PE_SQRT2_DIV_3_F,sqrt(2.0)/3},
        {PE_SQRT3_F,sqrt(3.0)}, {PE_INV_SQRT3_F,1/sqrt(3.0)}
    };
    for (size_t i=0; i<sizeof Constants/sizeof Constants[0]; ++i)
        CHECK(Constants[i].Value == (float)Constants[i].Expected);
    float Ramp = 0;
    const float Demand[] = {3,3,-2,-2}, Expected[] = {2,3,2,1};
    for (int i = 0; i < 4; ++i)
        CHECK(Ramp_Step(Demand[i], (Struct_Range){-3,i==3?1.0f:3.0f},200,100,0.01f,&Ramp).Value == Expected[i]);
    CHECK(!Ramp_Step(3,(Struct_Range){-1,1},-1,0,1,&Ramp).is_Valid && Ramp==1);
    CHECK(!Lim(3,(Struct_Range){-2,3}).is_Limited && Lim(3.1f,(Struct_Range){-2,3}).is_Limited);
    CHECK(!Lim(0,(Struct_Range){2,-3}).is_Valid && !Lim(INFINITY,(Struct_Range){0,1}).is_Valid);
    Struct_Fil State = {0};
    CHECK(LPF_Step(8,0.25f,&State).Value==8 && LPF_Step(12,0.25f,&State).Value==9);
    CHECK(State.Value==9 && LPF_Step(12,0.25f,&State).Value==9.75f);
    CHECK(!LPF_Step(NAN,0.25f,&State).is_Valid);
    State.is_Valid = false;
    CHECK(LPF_Step(4,0.25f,&State).Value==4 && !LPF_Step(4,0,&State).is_Valid);
    CHECK(NEAR(Ang_Wrap(-PE_PI_F/2),1.5*PE_PI_F) && Ang_Wrap(PE_TAU_F)==0);
    const float Turns[]={-128,-2,-1,-0.0f,0,1,2,128};
    for (unsigned j=0; j<sizeof Turns/sizeof Turns[0]; ++j) {
        const float Theta=Turns[j]*PE_TAU_F;
        const float X[]={nextafterf(Theta,-INFINITY),Theta,nextafterf(Theta,INFINITY)};
        for (int i=0; i<3; ++i) {
            const float Y=Ang_Wrap(X[i]);
            if (fabsf(X[i])>128*PE_TAU_F) { CHECK(isnan(Y)); continue; }
            float Ref=fmodf(X[i],PE_TAU_F);
            if (Ref<0) Ref+=PE_TAU_F;
            if (Ref>=PE_TAU_F) Ref=0;
            CHECK(!memcmp(&Ref,&Y,sizeof Y));
        }
    }
    CHECK(isnan(Ang_Wrap(NAN)) && isnan(Ang_Wrap(INFINITY)));
    float U, Next;
    CHECK(PI_Reg_Step(2,1,0.5f,-3,3,0.5f,&U,&Next) && U==2.5f && Next==1);
    CHECK(PI_Reg_Step(2,1,0.5f,-3,3,Next,&U,&Next) && U==3 && Next==1);
    const Struct_Range Unit={-1,1};
    CHECK(!In_Range(2,Unit) && !Lim(0,(Struct_Range){NAN,1}).is_Valid);
    CHECK(!Lim(0,(Struct_Range){-1,NAN}).is_Valid);
    Ramp=0;
    CHECK(!Ramp_Step(0,Unit,1,1,1,NULL).is_Valid);
    CHECK(!Ramp_Step(0,(Struct_Range){1,0},1,1,1,&Ramp).is_Valid);
    CHECK(!Ramp_Step(0,Unit,1,1,0,&Ramp).is_Valid && !Ramp_Step(0,Unit,1,-1,1,&Ramp).is_Valid);
    CHECK(!Ramp_Step(1,Unit,FLT_MAX,1,2,&Ramp).is_Valid && !Ramp);
    CHECK(Ramp_Step(2,Unit,2,1,1,&Ramp).is_Limited && Ramp==1);
    CHECK(Ramp_Step(0.1f,(Struct_Range){0,0.1f},1,1,1,&Ramp).is_Limited && Ramp==0.1f);
    Ramp=-2;
    CHECK(Ramp_Step(0,Unit,0.1f,1,1,&Ramp).Value==-1);
    Ramp=0x1.8p+104f;
    CHECK(!Ramp_Step(FLT_MAX,(Struct_Range){0,FLT_MAX},FLT_MAX,1,1,&Ramp).is_Valid);
    CHECK(Ramp==0x1.8p+104f && !LPF_Step(1,1,NULL).is_Valid);
    CHECK(!LPF_Step(1,1.1f,&State).is_Valid);
    CHECK(LPF_Step(FLT_MAX,1,&State).Value==FLT_MAX);
    CHECK(!LPF_Step(-FLT_MAX,0.5f,&State).is_Valid && State.Value==FLT_MAX);
    return 0;
}

/* 参考相轴直接投影。逆变换另给四轴输入，避免正逆两个错误互相抵消。 */
static int Test_Internal_Transform(void)
{
    const double PI = acos(-1.0);
    const Struct_Axes Axes = {{-1,3,-2,1}};
    for (int Shared=0; Shared<=1; ++Shared) for (int k=0; k<16; ++k) {
        const double A=k*PI/8, B=Shared ? A-PI/6 : A+0.37;
        const float Ang[2]={(float)A,(float)(B<0 ? B+2*PI : B)};
        Struct_Phs Phs, Actual;
        Struct_Axes Fbk;
        for (int N=0; N<6; ++N) {
            const double X=(N<3 ? A : B)-(N%3)*2*PI/3;
            Phs.X[N]=(float)((N<3 ? 1 : -3)*cos(X)-(N<3 ? 2 : 4)*sin(X));
        }
        CHECK(Phs_To_Axes_Prepared(&Phs,Ang,Shared!=0,&Fbk));
        for (int i=0; i<4; ++i) CHECK(NEAR(Fbk.X[i],Axes.X[i]));
        CHECK(Axes_To_Phs_Prepared(&Axes,Ang,Shared!=0,&Actual));
        for (int N=0; N<6; ++N) CHECK(NEAR(Actual.X[N],Phs.X[N]));
    }
    /* 仅用有限输入，分别使共模和差模的 d、q 加减法溢出。 */
    for (int i=0; i<4; ++i) {
        Struct_Dq Pair[2]={{0}};
        const float Second=i<2 ? FLT_MAX : -FLT_MAX;
        if (i%2) { Pair[0].Qx=FLT_MAX; Pair[1].Qx=Second; }
        else { Pair[0].Dx=FLT_MAX; Pair[1].Dx=Second; }
        Struct_Axes Keep=Axes;
        CHECK(!TransCmdm(Pair,&Keep));
        for (int j=0;j<4;++j) CHECK(Keep.X[j]==Axes.X[j]);
        Struct_Axes Wide={{0}};
        Wide.X[i%2]=FLT_MAX;
        Wide.X[2+i%2]=-Second;
        const float Zero[2]={0};
        Struct_Phs Old={{1,2,3,4,5,6}};
        CHECK(!Axes_To_Phs_Prepared(&Wide,Zero,false,&Old));
        for (int j=0;j<6;++j) CHECK(Old.X[j]==j+1);
    }
    return 0;
}

static int Test_Transform(void)
{
    CHECK(!Test_Internal_Transform());
    const float Ang[2] = {0,-PE_PI_F/6};
    Struct_Phs Phs_In = {{0,1.7320508f,-1.7320508f,1,1,-2}}, Back;
    Struct_Axes Axes_Out;
    CHECK(Phs_To_Axes(&Phs_In,Ang,&Axes_Out) && Axes_To_Phs(&Axes_Out,Ang,&Back));
    for (int N = 0; N < 4; ++N) CHECK(NEAR(Axes_Out.X[N],N==1?2:0));
    for (int N = 0; N < 6; ++N) CHECK(NEAR(Back.X[N],Phs_In.X[N]));
    /* 外部角度仍需归一化，任一角失效不得写一半。 */
    const float Turns = 128.0f*PE_TAU_F;
    const float Edges[] = {-PE_TAU_F/4,PE_TAU_F,-Turns,Turns,
                           nextafterf(Turns,INFINITY),nextafterf(-Turns,-INFINITY),NAN,INFINITY};
    for (int k=0;k<8;++k) {
        const float A[2] = {0,Edges[k]};
        Struct_Axes Axes = {{5,6,7,8}};
        Struct_Phs Phs = {{9,8,7,6,5,4}};
        CHECK(Phs_To_Axes(&Phs_In,A,&Axes)==(k<4));
        CHECK(Axes_To_Phs(&Axes_Out,A,&Phs)==(k<4));
        if (k<4) {
            CHECK(NEAR(Phs.X[3],k ? 0 : 2) && NEAR(Phs.X[4],k ? 1.7320508 : -1));
            CHECK(NEAR(Axes.X[0],k ? 0.5 : -0.8660254));
        } else {
            for (int j=0;j<4;++j) CHECK(Axes.X[j]==5+j);
            for (int j=0;j<6;++j) CHECK(Phs.X[j]==9-j);
        }
    }
    for (int k = 0; k < 17; ++k) {
        const float A[2] = {k*PE_PI_F/8,k*PE_PI_F/8-PE_PI_F/6};
        for (int N = 0; N < 6; ++N) {
            const double Theta = A[N/3] - (N%3)*2.094395102393195;
            Phs_In.X[N] = (float)((N<3?1:-3)*cos(Theta) - (N<3?2:4)*sin(Theta));
        }
        CHECK(Phs_To_Axes(&Phs_In,A,&Axes_Out) && Axes_To_Phs(&Axes_Out,A,&Back));
        CHECK(NEAR(Axes_Out.X[0],-1) && NEAR(Axes_Out.X[1],3) && NEAR(Axes_Out.X[2],-2) && NEAR(Axes_Out.X[3],1));
        for (int N = 0; N < 6; ++N) CHECK(NEAR(Back.X[N],Phs_In.X[N]));
    }
    /* 两桥零角同输入，独立按单精度倒数及乘积分别舍入。 */
    const float Zero[2] = {0,0};
    Phs_In = (Struct_Phs){{2,1,-2,2,1,-2}};
    CHECK(Phs_To_Axes(&Phs_In,Zero,&Axes_Out));
    CHECK(Axes_Out.X[PE_MD] == 1.6666667461395264f && Axes_Out.X[PE_MQ] == 1.7320507764816284f);
    CHECK(Axes_Out.X[PE_DD] == 0 && Axes_Out.X[PE_DQ] == 0);
    Struct_Dq Cur[2] = {{-3,4},{1,2}};
    CHECK(TransCmdm(Cur,&Axes_Out) && Axes_Out.X[0]==-1 && Axes_Out.X[1]==3 && Axes_Out.X[2]==2 && Axes_Out.X[3]==-1);
    CHECK(!TransCmdm(NULL,&Axes_Out) && !TransCmdm(Cur,NULL));
    CHECK(!iTransCmdm(NULL,Cur) && !iTransCmdm(&Axes_Out,NULL));
    const Struct_Axes Invalid={{NAN,0,0,0}};
    CHECK(!iTransCmdm(&Invalid,Cur) && Cur[0].Dx==-3 && Cur[1].Qx==2);
    CHECK(!Phs_To_Axes(NULL,Ang,&Axes_Out) && !Phs_To_Axes(&Phs_In,NULL,&Axes_Out) && !Phs_To_Axes(&Phs_In,Ang,NULL));
    CHECK(!Axes_To_Phs(NULL,Ang,&Back) && !Axes_To_Phs(&Axes_Out,NULL,&Back) && !Axes_To_Phs(&Axes_Out,Ang,NULL));
    const float Bad_Ang[]={NAN,0};
    CHECK(!Phs_To_Axes(&Phs_In,Bad_Ang,&Axes_Out) && !Axes_To_Phs(&Axes_Out,Bad_Ang,&Back));
    CHECK(!Axes_To_Phs(&Invalid,Ang,&Back));
    /* 两个 dq 分量有限，旋转后的相电压可能溢出。 */
    const Struct_Axes High={{FLT_MAX,FLT_MAX,0,0}};
    const float Eighth[]={PE_PI_F/4,0};
    const Struct_Phs Keep=Back;
    CHECK(!Axes_To_Phs(&High,Eighth,&Back) && !memcmp(&Back,&Keep,sizeof Keep));
    Phs_In.X[5] = NAN;
    CHECK(!Phs_To_Axes(&Phs_In,Ang,&Axes_Out));
    return 0;
}

static const Struct_Bridge Standard = {3,{0.1f,0.9f}};
static const Struct_Mtr Nominal_Mtr = {0.1f,0.05f,{{0.002f,0.003f,0.001f,0.0015f}},4};

static int Test_Mod(void)
{
    Struct_Bridge Bridge_B[2] = {Standard,Standard};
    Struct_Phs Phs = {{15,0,-15,7.5f,0,-7.5f}};
    float Volt[2] = {30,30};
    Struct_Mod Mod;
    CHECK(PWM_Mod_Step(&Phs,Bridge_B,Volt,24,&Mod) && Mod.Span_Lim_Mask==1);
    CHECK(Mod.Span[0]==30 && Mod.Span[1]==15 && NEAR(Mod.Scale[0],0.8) && Mod.Scale[1]==1);
    const double Ideal[] = {0.9,0.5,0.1,0.75,0.5,0.25};
    for (int N=0; N<6; ++N) CHECK(NEAR(Mod.Duty.X[N],Ideal[N]));
    const Struct_Mod First=Mod;
    CHECK(!Bridge_Valid(NULL));
    CHECK(!PWM_Mod_Step(NULL,Bridge_B,Volt,24,&Mod) && !PWM_Mod_Step(&Phs,NULL,Volt,24,&Mod));
    CHECK(!PWM_Mod_Step(&Phs,Bridge_B,NULL,24,&Mod) && !PWM_Mod_Step(&Phs,Bridge_B,Volt,24,NULL));
    /* 两桥单独失配，错误配置不得发布半组结果。 */
    for (int k=0;k<5;++k) {
        Struct_Bridge Bad=Standard;
        if (k==0) Bad.Cur_Peak_Max=0;
        if (k==1) Bad.Cur_Peak_Max=INFINITY;
        if (k==2) Bad.Duty.Low=-0.1f;
        if (k==3) Bad.Duty.High=Bad.Duty.Low;
        if (k==4) Bad.Duty.High=1.1f;
        Bridge_B[k%2]=Bad;
        CHECK(!PWM_Mod_Step(&Phs,Bridge_B,Volt,24,&Mod) && !memcmp(Mod.Duty.X,First.Duty.X,sizeof Mod.Duty.X));
        Bridge_B[k%2]=Standard;
    }
    Phs.X[0]=45; Phs.X[2]=-45;
    CHECK(PWM_Mod_Step(&Phs,Bridge_B,Volt,24,&Mod) && Mod.Span_Lim_Mask==1);
    CHECK(!memcmp(Mod.Duty.X+3,First.Duty.X+3,3*sizeof(float)));
    Phs=(Struct_Phs){{7.5f,0,-7.5f,15,0,-15}};
    CHECK(PWM_Mod_Step(&Phs,Bridge_B,Volt,24,&Mod) && Mod.Span_Lim_Mask==2);
    for (int i=0;i<6;++i) CHECK(NEAR(Mod.Duty.X[i],Ideal[(i+3)%6]));

    /* 同一指令仅交换实测，两座桥的限制位和比例均随之交换。 */
    Phs=(Struct_Phs){{15,0,-15,15,0,-15}};
    for (int j=0;j<2;++j) {
        Volt[j]=30; Volt[1-j]=48;
        CHECK(PWM_Mod_Step(&Phs,Bridge_B,Volt,24,&Mod) && Mod.Span_Lim_Mask==(1U<<j));
        CHECK(NEAR(Mod.Scale[j],0.8) && Mod.Scale[1-j]==1);
        CHECK(NEAR(Mod.Duty.X[3*j],0.9) && NEAR(Mod.Duty.X[3*j+2],0.1));
        CHECK(Mod.Duty.X[3*(1-j)]==0.8125f && Mod.Duty.X[3*(1-j)+2]==0.1875f);
    }
    Volt[0]=30; Volt[1]=48;
    Phs.X[3]=32; Phs.X[5]=-32;
    CHECK(PWM_Mod_Step(&Phs,Bridge_B,Volt,24,&Mod) && Mod.Span_Lim_Mask==3);
    CHECK(NEAR(Mod.Scale[0],0.8) && NEAR(Mod.Scale[1],0.6));
    Phs=(Struct_Phs){{6,0,-6,6,0,-6}};
    const float In[]={0,9,18,23,nextafterf(24,0),24,nextafterf(24,INFINITY),30};
    for (unsigned i=0;i<sizeof In/sizeof In[0];++i) {
        Volt[0]=In[i];
        CHECK(PWM_Mod_Step(&Phs,Bridge_B,Volt,24,&Mod) && !Mod.Span_Lim_Mask);
        CHECK(Volt[0]==In[i] && Mod.Duty.X[3]==0.625f && Mod.Duty.X[5]==0.375f);
        CHECK(NEAR(Mod.Duty.X[0],0.5+6.0/fmax(24,In[i])));
        CHECK(NEAR(Mod.Duty.X[2],0.5-6.0/fmax(24,In[i])));
    }
    const float Edge_V[]={23,24,24.5f,25,60};
    const double Top[]={0.75,0.75,0.744897959,0.74,0.6};
    for (int j=0;j<2;++j) for (int i=0;i<5;++i) {
        Volt[j]=Edge_V[i]; Volt[1-j]=48;
        CHECK(PWM_Mod_Step(&Phs,Bridge_B,Volt,24,&Mod) && Mod.Span_Lim_Mask==0);
        CHECK(NEAR(Mod.Duty.X[3*j],Top[i]) && NEAR(Mod.Duty.X[3*j+2],1-Top[i]));
        CHECK(Mod.Duty.X[3*(1-j)]==0.625f && Mod.Duty.X[3*(1-j)+2]==0.375f);
    }
    Volt[0]=Volt[1]=10;
    Phs=(Struct_Phs){{6,0,-6,3,0,-3}};
    CHECK(PWM_Mod_Step(&Phs,Bridge_B,Volt,24,&Mod) && !Mod.Span_Lim_Mask);
    CHECK(Mod.Duty.X[0]==0.75f && Mod.Duty.X[2]==0.25f && Mod.Duty.X[3]==0.625f && Mod.Duty.X[5]==0.375f);
    Volt[1]=5;
    Phs=(Struct_Phs){{3,0,-3,3,0,-3}};
    CHECK(PWM_Mod_Step(&Phs,Bridge_B,Volt,24,&Mod) && !Mod.Span_Lim_Mask);
    CHECK(Mod.Duty.X[0]==0.625f && Mod.Duty.X[2]==0.375f && !memcmp(Mod.Duty.X,Mod.Duty.X+3,3*sizeof(float)));
    Phs=(Struct_Phs){{6,0,-6,6,0,-6}};
    Volt[0]=48; Volt[1]=30;
    CHECK(PWM_Mod_Step(&Phs,Bridge_B,Volt,24,&Mod) && Mod.Duty.X[0]==0.625f && NEAR(Mod.Duty.X[3],0.7));
    CHECK(!PWM_Mod_Step(&Phs,Bridge_B,NULL,24,&Mod) && !PWM_Mod_Step(&Phs,Bridge_B,Volt,0,&Mod));
    CHECK(!PWM_Mod_Step(&Phs,Bridge_B,Volt,NAN,&Mod) && !PWM_Mod_Step(&Phs,Bridge_B,Volt,INFINITY,&Mod));
    Volt[1]=NAN;
    CHECK(!PWM_Mod_Step(&Phs,Bridge_B,Volt,24,&Mod));
    Volt[1]=30;
    Phs=(Struct_Phs){{3,0,-3,15,0,-15}};
    CHECK(PWM_Mod_Step(&Phs,Bridge_B,Volt,24,&Mod) && Mod.Span_Lim_Mask==2 && Mod.is_Duty_Corrected);
    CHECK(Mod.Duty.X[0]==0.5625f && Mod.Duty.X[5]==0.1f && Mod.Scale[0]==1);
    Struct_Mod Saved;
    memcpy(&Saved,&Mod,sizeof Mod);
    Phs.X[0]=FLT_MAX;
    CHECK(!PWM_Mod_Step(&Phs,Bridge_B,Volt,24,&Mod) && !memcmp(&Mod,&Saved,sizeof Mod));
    Phs.X[0]=3;
    Phs.X[5]=NAN;
    CHECK(!PWM_Mod_Step(&Phs,Bridge_B,Volt,24,&Mod) && !memcmp(&Mod,&Saved,sizeof Mod));
    Phs=(Struct_Phs){{0}};
    const float Edge=FLT_MAX*0.5f;
    for (int j=0;j<3;++j) Phs.X[j]=Edge;
    CHECK(PWM_Mod_Step(&Phs,Bridge_B,Volt,24,&Mod) && Mod.Scale[0]==1 && Mod.Duty.X[0]==0.5f);
    Phs.X[2]=nextafterf(Edge,INFINITY);
    CHECK(!PWM_Mod_Step(&Phs,Bridge_B,Volt,24,&Mod));
    Phs.X[2]=FLT_MAX;
    CHECK(!PWM_Mod_Step(&Phs,Bridge_B,Volt,24,&Mod));
    Phs.X[2]=NAN;
    CHECK(!PWM_Mod_Step(&Phs,Bridge_B,Volt,24,&Mod));
    /* 非对称窗口上端的单精度舍入应修正到界内。 */
    Bridge_B[0].Duty=(Struct_Range){0.14f,0.91f};
    Phs=(Struct_Phs){{25,0,-25,0,0,0}};
    CHECK(PWM_Mod_Step(&Phs,Bridge_B,Volt,24,&Mod) && Mod.Span_Lim_Mask==1 && Mod.is_Duty_Corrected);
    CHECK(Mod.Duty.X[0]==0.91f && Mod.Duty.X[2]>=0.14f && Mod.Duty.X[3]==0.5f);
    Bridge_B[0].Duty=(Struct_Range){0.2f,0.7f};
    Phs=(Struct_Phs){{0}};
    CHECK(PWM_Mod_Step(&Phs,Bridge_B,Volt,24,&Mod) && !Mod.Span_Lim_Mask && !Mod.is_Duty_Corrected);
    CHECK(Mod.Duty.X[0]==0.45f && Mod.Duty.X[5]==0.5f);
    Phs=(Struct_Phs){{21,0,-21,0,0,0}};
    CHECK(PWM_Mod_Step(&Phs,Bridge_B,Volt,24,&Mod) && Mod.Span_Lim_Mask==1);
    CHECK(Mod.Duty.X[0]==0.7f && Mod.Duty.X[1]==0.45f && Mod.Duty.X[2]==0.2f);
    /* 异母线、异区间、异中心，UVW 用自己的增益。 */
    Bridge_B[0].Duty=(Struct_Range){0.125f,0.875f};
    Bridge_B[1].Duty=(Struct_Range){0.375f,0.875f};
    Volt[0]=32; Volt[1]=64;
    Phs=(Struct_Phs){{24,0,-24,1,5,9}};
    CHECK(PWM_Mod_Step(&Phs,Bridge_B,Volt,24,&Mod) && Mod.Scale[0]==0.5f &&
          Mod.Span_Lim_Mask==1 && !Mod.is_Duty_Corrected);
    const float Expected[]={0.875f,0.5f,0.125f,0.5625f,0.625f,0.6875f};
    for (int N=0; N<6; ++N) CHECK(Mod.Duty.X[N]==Expected[N]);
    const float Edge_12[]={nextafterf(12,0),12,nextafterf(12,INFINITY)};
    for (int i=0;i<3;++i) {
        Phs.X[0]=Edge_12[i]; Phs.X[2]=-Edge_12[i];
        CHECK(PWM_Mod_Step(&Phs,Bridge_B,Volt,24,&Mod) && Mod.Span_Lim_Mask==(i==2));
    }
    /* 比例下溢、限幅与非限幅倒数溢出，失败不发布。 */
    Bridge_B[0].Duty=(Struct_Range){0,FLT_MIN};
    Phs=(Struct_Phs){{FLT_MAX/2,0,0,0,0,0}};
    CHECK(!PWM_Mod_Step(&Phs,Bridge_B,Volt,24,&Mod));
    const float Tiny=nextafterf(0,1);
    Bridge_B[0]=Standard; Volt[0]=Tiny;
    Phs.X[0]=Tiny*2;
    CHECK(!PWM_Mod_Step(&Phs,Bridge_B,Volt,Tiny,&Mod));
    Phs.X[0]=0;
    CHECK(!PWM_Mod_Step(&Phs,Bridge_B,Volt,Tiny,&Mod));

    /* 极大母线对应次正规倒数。分别检查未限幅及限幅路径的有限输出。 */
    Volt[0]=FLT_MAX;
    Phs=(Struct_Phs){{FLT_MAX/4,0,-FLT_MAX/4,0,0,0}};
    CHECK(PWM_Mod_Step(&Phs,Bridge_B,Volt,24,&Mod) && !Mod.Span_Lim_Mask && Mod.Scale[0]==1);
    CHECK(NEAR(Mod.Duty.X[0],0.75f) && NEAR(Mod.Duty.X[2],0.25f));
    Phs.X[0]=Edge;
    Phs.X[2]=-Edge;
    CHECK(PWM_Mod_Step(&Phs,Bridge_B,Volt,24,&Mod) && Mod.Span_Lim_Mask==1 && Mod.Scale[0]>0);
    CHECK(NEAR(Mod.Duty.X[0],Standard.Duty.High) && NEAR(Mod.Duty.X[2],Standard.Duty.Low));
    return 0;
}

/* 比例按物理量核对。C 相末位和修正标志使用独立的 PC 单精度参考。 */
static int Test_Mod_Div(void)
{
    const struct {
        float Bus, Amp, Duty_C;
        Struct_Range Duty;
        bool is_Span_Limited, is_Duty_Corrected;
    } Cases[]={
        /* 电压下限、区间和严格跨度比较。 */
        {  9,  4,0.333333313f,{0.1f,0.9f},false,false},
        { 26, 11,0.100000024f,{0.1f,0.9f},true, false},
        {300,155,0.100000024f,{0.1f,0.9f},true, false},
        {  3,  3,0.375f,      {0.15f,0.85f},false,false},
        { 23, 21,0.100000024f,{0.1f,0.9f},true, false},
        /* 30 V 下分别触发饱和后端点修正、区分乘倒数与逐相直接相除。 */
        { 30, 15,0.1f,        {0.1f,0.9f},true, true},
        { 30,  6,0.299999982f,{0.1f,0.9f},false,false}
    };
    for (unsigned i=0;i<sizeof Cases/sizeof Cases[0];++i) {
        const float Volt[]={Cases[i].Bus,48};
        Struct_Bridge Bridge_B[2]={Standard,Standard};
        Bridge_B[0].Duty=Cases[i].Duty;
        const float Amp=Cases[i].Amp;
        const Struct_Phs Phs={{Amp,0,-Amp,0,0,0}};
        Struct_Mod Mod;
        CHECK(PWM_Mod_Step(&Phs,Bridge_B,Volt,24,&Mod));
        CHECK(Mod.Span_Lim_Mask==Cases[i].is_Span_Limited && Mod.is_Duty_Corrected==Cases[i].is_Duty_Corrected);
        CHECK(Mod.Duty.X[2]==Cases[i].Duty_C && Mod.Duty.X[1]==0.5f);
        CHECK(NEAR(Mod.Scale[0],Cases[i].is_Span_Limited ? 0.8*fmax(24,Volt[0])/(2*Amp) : 1));
        CHECK(Mod.Scale[1]==1 && Mod.Span[1]==0);
        for (int k=3;k<6;++k) CHECK(Mod.Duty.X[k]==0.5f);
    }
    return 0;
}

static int Test_Cur(void)
{
    Struct_Axes Ff, Zero = {{0}}, Fbk = {{-1,2,1,-2}};
    CHECK(Cur_Decouple_Step(&Nominal_Mtr,Fbk,100,&Ff));
    const float Ref[] = {-0.6f,4.8f,0.3f,0.1f};
    for (int N = 0; N < 4; ++N) CHECK(NEAR(Ff.X[N],Ref[N]));
    CHECK(!Cur_Decouple_Step(&Nominal_Mtr,Fbk,100,NULL) && !Cur_Decouple_Step(NULL,Fbk,100,&Ff));
    CHECK(!Cur_Decouple_Step(&Nominal_Mtr,Fbk,NAN,&Ff));
    Struct_Mtr Extreme=Nominal_Mtr;
    Extreme.Inductance.X[PE_MQ]=FLT_MAX;
    CHECK(!Cur_Decouple_Step(&Extreme,Fbk,100,&Ff));
    for (int N = 0; N < 4; ++N) CHECK(NEAR(Ff.X[N],Ref[N]));
    CHECK(Cur_Decouple_Step(&Nominal_Mtr,Fbk,-100,&Ff));
    for (int N = 0; N < 4; ++N) CHECK(NEAR(Ff.X[N],-Ref[N]));
    Struct_Cur_Gain Gain = {{{2,2,2,2}},{{0.2f,0.2f,0.2f,0.2f}},{{-5,5},{-5,5},{-5,5},{-5,5}},false};
    Struct_Cur_Reg Reg;
    Fbk = (Struct_Axes){{0,0,0,0.5f}};
    CHECK(Cur_Ctrl_Step(&Nominal_Mtr,&Gain,Zero,Fbk,0,Zero,&Reg));
    CHECK(Reg.Volt_Cmd.X[3]==-1 && NEAR(Reg.Integral_Cand.X[3],-0.1));
    Struct_Dq Dq[2];
    CHECK(iTransCmdm(&Reg.Volt_Cmd,Dq) && Dq[0].Qx==1 && Dq[1].Qx==-1);
    Struct_Cur_Reg Cand;
    Gain.is_Decouple = true;
    /* 已构建组直调，区分比例原值、轴限幅、解耦后命令和积分候选。 */
    const Struct_Axes Actual={{-1,2,1,-2}}, Initial={{4,-0.5f,1,0}};
    const double Volt_PI_Pre_Sat[4]={6,-4.5,-1,4}, Volt_Cmd[4]={4.4,0.3,-0.7,4.1}, Integral_Cand[4]={4,-0.9,0.8,0.4};
    CHECK(Cur_Ctrl_Prepared_Step(&Nominal_Mtr,&Gain,&Zero,&Actual,100,&Initial,&Cand));
    CHECK(Cand.PI_Lim_Mask==1);
    for (int j=0;j<4;++j) {
        CHECK(NEAR(Cand.Volt_PI_Pre_Sat.X[j],Volt_PI_Pre_Sat[j]) && NEAR(Cand.Integral_Cand.X[j],Integral_Cand[j]));
        CHECK(NEAR(Cand.Volt_Ff.X[j],Ref[j]) && NEAR(Cand.Volt_Cmd.X[j],Volt_Cmd[j]));
    }
    CHECK(Cur_Ctrl_Step(&Nominal_Mtr,&Gain,Zero,Fbk,100,Zero,&Reg));
    CHECK(Cur_Ctrl_By_Ref_Step(&Nominal_Mtr,&Gain,&Zero,&Fbk,100,&Zero,&Cand));
    CHECK(Cand.PI_Lim_Mask==Reg.PI_Lim_Mask);
    for (int i=0; i<PE_AXES; ++i) {
        CHECK(Cand.Volt_PI_Pre_Sat.X[i]==Reg.Volt_PI_Pre_Sat.X[i] && Cand.Integral_Cand.X[i]==Reg.Integral_Cand.X[i]);
        CHECK(Cand.Volt_Cmd.X[i]==Reg.Volt_Cmd.X[i]);
        CHECK(Cand.Volt_Ff.X[i]==Reg.Volt_Ff.X[i]);
    }
    CHECK(!Cur_Ctrl_By_Ref_Step(&Nominal_Mtr,&Gain,&Zero,NULL,0,&Zero,&Cand));
    /* 最后一轴失败，前面三轴的候选也不得交付。 */
    Cand.Integral_Cand = (Struct_Axes){{1,2,3,4}};
    Gain.Kp.X[3] = NAN;
    CHECK(!Cur_Ctrl_Step(&Nominal_Mtr,&Gain,Zero,Fbk,0,Zero,&Reg));
    CHECK(!Cur_Ctrl_By_Ref_Step(&Nominal_Mtr,&Gain,&Zero,&Fbk,0,&Zero,&Cand));
    for (int i=0; i<PE_AXES; ++i) CHECK(Cand.Integral_Cand.X[i]==i+1);
    /* 先区分静态域错误，再让合法增益在前三轴完成后才溢出。 */
    Gain.Kp.X[3]=2;
    Fbk.X[3]=-2;
    unsigned char Pre[sizeof Cand];
    memcpy(Pre,&Cand,sizeof Cand);
    CHECK(!Cur_Ctrl_By_Ref_Step(&Nominal_Mtr,NULL,&Zero,&Fbk,0,&Zero,&Cand));
    CHECK(!Cur_Ctrl_By_Ref_Step(&Nominal_Mtr,&Gain,NULL,&Fbk,0,&Zero,&Cand));
    CHECK(!Cur_Ctrl_By_Ref_Step(&Nominal_Mtr,&Gain,&Zero,&Fbk,0,NULL,&Cand));
    CHECK(!Cur_Ctrl_By_Ref_Step(&Nominal_Mtr,&Gain,&Zero,&Fbk,0,&Zero,NULL));
    CHECK(!memcmp(Pre,&Cand,sizeof Cand));
    for (int k=0;k<18;++k) {
        Struct_Cur_Gain Bad=Gain;
        Struct_Axes Integral_Old=Zero;
        Struct_Mtr Mtr=Nominal_Mtr;
        float Omega_Elec=0;
        if (k==0) Bad.Kp.X[3]=-1;
        if (k==1) Bad.Ki_Ts.X[3]=INFINITY;
        if (k==2) Bad.Volt[3]=(Struct_Range){0,0};
        if (k==3) Bad.Volt[3]=(Struct_Range){1,2};
        if (k==4) Integral_Old.X[3]=NAN;
        if (k==5) Bad.Kp.X[3]=FLT_MAX;
        if (k==6) Bad.Ki_Ts.X[3]=FLT_MAX;
        if (k==7) { Mtr.Inductance.X[3]=FLT_MAX; Omega_Elec=1; }
        if (k==8) { Bad.is_Decouple=false; Omega_Elec=NAN; }
        if (k==9) Bad.Ki_Ts.X[0]=-1;
        if (k==10) Bad.Kp.X[1]=NAN;
        if (k==11) Mtr.Np=0;
        if (k==12) Mtr.Psif=0;
        if (k==13) Mtr.Psif=INFINITY;
        if (k==14) Mtr.Rs=0;
        if (k==15) Mtr.Rs=NAN;
        if (k==16) Mtr.Inductance.X[0]=0;
        if (k==17) Mtr.Inductance.X[1]=INFINITY;
        CHECK(!Cur_Ctrl_By_Ref_Step(&Mtr,&Bad,&Zero,&Fbk,Omega_Elec,&Integral_Old,&Cand));
        CHECK(!memcmp(Pre,&Cand,sizeof Cand));
    }
    /* 有限的轴命令与前馈单独可表示，只有相加才溢出。 */
    Struct_Mtr High=Nominal_Mtr;
    Struct_Cur_Gain Wide=Gain;
    Struct_Axes Demand={{0,1,0,0}};
    High.Psif=2;
    Wide.Kp.X[1]=FLT_MAX*0.75f;
    Wide.Volt[1].High=FLT_MAX;
    CHECK(!Cur_Ctrl_By_Ref_Step(&High,&Wide,&Demand,&Zero,FLT_MAX/4,&Zero,&Cand));
    CHECK(!memcmp(Pre,&Cand,sizeof Cand));
    Gain.is_Decouple=false;
    Zero.X[3]=0.5f;
    CHECK(Cur_Ctrl_By_Ref_Step(&Nominal_Mtr,&Gain,&Zero,&Fbk,0,&Zero,&Cand));
    CHECK(Cand.Volt_PI_Pre_Sat.X[3]==5.5f && Cand.Volt_Cmd.X[3]==5 && Cand.PI_Lim_Mask==8);
    for (int j=0;j<4;++j) CHECK(Cand.Volt_Ff.X[j]==0);
    return 0;
}

static int Test_Allocation_Edges(void)
{
    const Struct_Cur_Cmd_Cfg Valid={.Trq_Lim={-3,3},.Min_Dx=-3,.Trq_Factor_Min=0.01f};
    Struct_Cur_Cmd_Cfg Cur_Cmd_Cfg=Valid;
    Struct_Mtr Mtr=Nominal_Mtr;
    Struct_Bridge Bridge_B[2]={Standard,Standard};
    float Factor=7;
    Struct_Cur_Point Point={.Trq_Est=7};
    CHECK(!Cur_Cmd_Cfg_Valid(NULL));
    const Struct_Harm Harm={1,1,0};
    for (int k=0;k<10;++k) {
        Struct_Cur_Cmd_Cfg Invalid=Valid;
        if (k>=5) {
            Invalid.Harm_Cnt=1;
            Invalid.Harm_Omega_Elec_Max=1;
            Invalid.Harm[0]=Harm;
        }
        switch (k) {
        case 0: Invalid.Trq_Lim.Low=1; break;
        case 1: Invalid.Min_Dx=1; break;
        case 2: Invalid.Min_Dx=-INFINITY; break;
        case 3: Invalid.Trq_Factor_Min=0; break;
        case 4: Invalid.Trq_Factor_Min=INFINITY; break;
        case 5: Invalid.Harm_Omega_Elec_Max=0; break;
        case 6: Invalid.Harm_Omega_Elec_Max=INFINITY; break;
        case 7: Invalid.Harm[0].Order=0; break;
        case 8: Invalid.Harm[0].Amplitude=INFINITY; break;
        default: Invalid.Harm[0].Theta_Offs=NAN; break;
        }
        CHECK(!Cur_Cmd_Cfg_Valid(&Invalid));
    }
    CHECK(!Cur_Cmd_Gen_Step(&Mtr,&Cur_Cmd_Cfg,Bridge_B,0,0,0,NULL,NULL));
    CHECK(!Cur_Cmd_Gen_Step(&Mtr,NULL,Bridge_B,0,0,0,NULL,&Point));
    CHECK(!Cur_Cmd_Gen_Step(&Mtr,&Cur_Cmd_Cfg,NULL,0,0,0,NULL,&Point));
    CHECK(!Cur_Cmd_Gen_Step(&Mtr,&Cur_Cmd_Cfg,Bridge_B,NAN,0,0,NULL,&Point));
    CHECK(!Cur_Cmd_Gen_Step(NULL,&Cur_Cmd_Cfg,Bridge_B,0,0,0,NULL,&Point));
    const Struct_Range Trq_Lim[]={{-1,-0.1f},{-1,4},{1,-1}};
    for (int k=0;k<3;++k)
        CHECK(!Cur_Cmd_Gen_Range_Step(&Mtr,&Cur_Cmd_Cfg,Trq_Lim[k],Bridge_B,0,0,-2,NULL,&Point));
    Mtr.Psif=FLT_MAX;
    CHECK(!Trq_Factor_Zero_Dx_Bind(&Mtr,&Cur_Cmd_Cfg,0,&Factor) && Factor==7);
    CHECK(!Cur_Cmd_Gen_Step(&Mtr,&Cur_Cmd_Cfg,Bridge_B,0,0,0,NULL,&Point));
    Mtr.Psif=0.0001f;
    Struct_Dq Direct={0,-2};
    CHECK(!Cur_Cmd_Gen_Step(&Mtr,&Cur_Cmd_Cfg,Bridge_B,0,0,0,NULL,&Point));
    CHECK(!Cur_Cmd_Gen_Step(&Mtr,&Cur_Cmd_Cfg,Bridge_B,0,0,0,&Direct,&Point));
    Mtr=Nominal_Mtr;
    Struct_Cur_Point Limited;
    const Struct_Range Narrow={-1,1};
    CHECK(Cur_Cmd_Gen_Range_Step(&Mtr,&Cur_Cmd_Cfg,Narrow,Bridge_B,0,0,-2,NULL,&Limited));
    CHECK(Limited.is_Derated && NEAR(Limited.Cur.X[PE_MQ],-5.0/3) && NEAR(Limited.Trq_Est,-1));
    CHECK(Cur_Cmd_Gen_Range_Step(&Mtr,&Cur_Cmd_Cfg,Narrow,Bridge_B,0,0,0,&Direct,&Limited));
    CHECK(Limited.is_Derated && NEAR(Limited.Cur.X[PE_MQ],-5.0/3) && NEAR(Limited.Trq_Est,-1));
    Direct.Dx=-4;
    CHECK(Cur_Cmd_Gen_Step(&Mtr,&Cur_Cmd_Cfg,Bridge_B,0,0,0,&Direct,&Limited));
    CHECK(Limited.is_Derated && Limited.Cur.X[PE_MD]==-3 && Limited.Cur.X[PE_MQ]==0);
    Direct.Dx=-2;
    Mtr.Inductance.X[PE_MQ]=FLT_MAX;
    CHECK(!Cur_Cmd_Gen_Step(&Mtr,&Cur_Cmd_Cfg,Bridge_B,0,0,0,&Direct,&Point));
    Mtr=Nominal_Mtr; Cur_Cmd_Cfg=Valid;
    Bridge_B[1].Cur_Peak_Max=0;
    CHECK(!Cur_Cmd_Gen_Step(&Mtr,&Cur_Cmd_Cfg,Bridge_B,0,0,0,NULL,&Point));
    Bridge_B[1].Cur_Peak_Max=1e19f;
    CHECK(!Cur_Cmd_Gen_Step(&Mtr,&Cur_Cmd_Cfg,Bridge_B,0,0,0,NULL,&Point));
    CHECK(Point.Trq_Est==7);
    /* 大转矩和反向转矩均限于较小桥峰值。旧投影无解的速度不影响基波。 */
    Bridge_B[1]=Standard;
    Cur_Cmd_Cfg.Trq_Lim.High=FLT_MAX;
    CHECK(Cur_Cmd_Gen_Step(&Mtr,&Cur_Cmd_Cfg,Bridge_B,0,0,FLT_MAX,NULL,&Point));
    CHECK(Point.is_Derated && Point.Cur.X[PE_MQ]==3 && NEAR(Point.Trq_Est,1.8));
    Cur_Cmd_Cfg=Valid;
    Bridge_B[0].Cur_Peak_Max=1;
    CHECK(Cur_Cmd_Gen_Step(&Mtr,&Cur_Cmd_Cfg,Bridge_B,2000,0,-1,NULL,&Point));
    CHECK(Point.is_Derated && Point.Cur.X[PE_MQ]==-1 && NEAR(Point.Trq_Est,-0.6));
    Bridge_B[0]=Standard;
    Cur_Cmd_Cfg.Harm_Cnt=1; Cur_Cmd_Cfg.Harm[0]=Harm; Cur_Cmd_Cfg.Harm_Omega_Elec_Max=1;
    Direct=(Struct_Dq){0,1};
    CHECK(Cur_Cmd_Gen_Step(&Mtr,&Cur_Cmd_Cfg,Bridge_B,0,0,0,&Direct,&Point) && !Point.Cur.X[PE_DD]);
    CHECK(Cur_Cmd_Gen_Step(&Mtr,&Cur_Cmd_Cfg,Bridge_B,2,0,1.2f,NULL,&Point) && Point.is_Injection_Removed);
    CHECK(NEAR(Point.Cur.X[PE_MQ],2) && Point.Cur.X[PE_DD]==0 && Point.Cur.X[PE_DQ]==0);
    Cur_Cmd_Cfg.Min_Dx=-0.5f;
    CHECK(Cur_Cmd_Gen_Step(&Mtr,&Cur_Cmd_Cfg,Bridge_B,0,0,0,NULL,&Point) && Point.is_Injection_Removed);
    Cur_Cmd_Cfg.Min_Dx=-3; Cur_Cmd_Cfg.Trq_Lim.Low=0; Cur_Cmd_Cfg.Harm[0].Theta_Offs=PE_PI_F/4;
    CHECK(Cur_Cmd_Gen_Step(&Mtr,&Cur_Cmd_Cfg,Bridge_B,0,0,0,NULL,&Point) && Point.is_Injection_Removed);
    Cur_Cmd_Cfg.Harm[0].Amplitude=1e22f;
    CHECK(Cur_Cmd_Gen_Step(&Mtr,&Cur_Cmd_Cfg,Bridge_B,0,0,0,NULL,&Point) && Point.is_Injection_Removed);
    Cur_Cmd_Cfg.Harm_Cnt=2;
    Cur_Cmd_Cfg.Harm[0]=Cur_Cmd_Cfg.Harm[1]=(Struct_Harm){1,FLT_MAX,0};
    CHECK(Cur_Cmd_Gen_Step(&Mtr,&Cur_Cmd_Cfg,Bridge_B,0,0,0,NULL,&Point) && Point.is_Injection_Removed);
    return 0;
}
static int Test_Cmd_Limits(void)
{
    Struct_Cur_Cmd_Cfg Cfg={.Trq_Lim={-3,3},.Min_Dx=-3,.Trq_Factor_Min=0.001f};
    Struct_Mtr Mtr=Nominal_Mtr;
    Mtr.Inductance.X[PE_MQ]=Mtr.Inductance.X[PE_MD];
    Struct_Bridge Bridge[2]={Standard,Standard};
    const Struct_Range Tight={-0.6f,0.9f}, Zero={0,0};
    Struct_Cur_Point P;
    for (int Sign=-1;Sign<=1;Sign+=2) {
        const float Expected=Sign>0 ? 1.5f : -1.0f;
        CHECK(Cur_Cmd_Gen_Step(&Mtr,&Cfg,Bridge,0,0,4.0f*Sign,NULL,&P));
        CHECK(P.is_Derated && P.Cur.X[PE_MQ]==3*Sign && NEAR(P.Trq_Est,1.8*Sign));
        CHECK(Cur_Cmd_Gen_Range_Step(&Mtr,&Cfg,Cfg.Trq_Lim,Bridge,0,0,4.0f*Sign,NULL,&P));
        CHECK(P.is_Derated && P.Cur.X[PE_MQ]==3*Sign && NEAR(P.Trq_Est,1.8*Sign));
        CHECK(Cur_Cmd_Gen_Range_Step(&Mtr,&Cfg,Tight,Bridge,0,0,2.0f*Sign,NULL,&P));
        CHECK(P.is_Derated && NEAR(P.Cur.X[PE_MQ],Expected) && NEAR(P.Trq_Est,0.6*Expected));
        const float Magnitude[]={nextafterf(3,0),3,nextafterf(3,4),3.1f,FLT_MAX};
        for (int k=0;k<5;++k) {
            const Struct_Dq In={0,Sign*Magnitude[k]};
            CHECK(Cur_Cmd_Gen_Step(&Mtr,&Cfg,Bridge,0,0,NAN,&In,&P));
            CHECK(P.is_Derated==(k>=2) && P.Cur.X[PE_MQ]==(k>=2 ? Sign*3 : In.Qx));
            CHECK(In.Qx==Sign*Magnitude[k] && !P.Cur.X[PE_MD] && !P.Cur.X[PE_DD] && !P.Cur.X[PE_DQ]);
        }
        Struct_Dq In={-2,3.0f*Sign};
        CHECK(Cur_Cmd_Gen_Step(&Mtr,&Cfg,Bridge,0,0,0,&In,&P));
        CHECK(P.is_Derated && P.Cur.X[PE_MD]==-2 && NEAR(P.Cur.X[PE_MQ],Sign*sqrt(5.0)));
        CHECK(Cur_Cmd_Gen_Range_Step(&Mtr,&Cfg,Tight,Bridge,0,0,0,&In,&P));
        CHECK(P.is_Derated && P.Cur.X[PE_MD]==-2 && NEAR(P.Cur.X[PE_MQ],Expected) && NEAR(P.Trq_Est,0.6*Expected));
        CHECK(Cur_Cmd_Gen_Range_Step(&Mtr,&Cfg,Zero,Bridge,0,0,0,&In,&P));
        CHECK(P.is_Derated && P.Cur.X[PE_MD]==-2 && !P.Cur.X[PE_MQ] && !P.Trq_Est);
        In=(Struct_Dq){4.0f*Sign,-2.0f*Sign};
        CHECK(Cur_Cmd_Gen_Step(&Mtr,&Cfg,Bridge,0,0,0,&In,&P));
        CHECK(P.is_Derated && P.Cur.X[PE_MD]==3*Sign && !P.Cur.X[PE_MQ]);
        for (int j=0;j<2;++j) {
            Bridge[j].Cur_Peak_Max=1.5f;
            In=(Struct_Dq){0,3.1f*Sign};
            CHECK(Cur_Cmd_Gen_Step(&Mtr,&Cfg,Bridge,0,0,0,&In,&P));
            CHECK(P.is_Derated && P.Cur.X[PE_MQ]==1.5f*Sign && NEAR(P.Trq_Est,0.9*Sign));
            Bridge[j]=Standard;
        }
        /* 2.6 的单精度平方需要舍入。用双精度平方差独立核对两端及其相邻值。 */
        const float Peak=2.6f, D[]={nextafterf(Peak,0),Peak,nextafterf(Peak,3),FLT_MAX};
        Bridge[0].Cur_Peak_Max=Bridge[1].Cur_Peak_Max=Peak;
        for (int k=0;k<4;++k) {
            In=(Struct_Dq){D[k]*Sign,1};
            CHECK(Cur_Cmd_Gen_Step(&Mtr,&Cfg,Bridge,0,0,0,&In,&P));
            CHECK(P.is_Derated && P.Cur.X[PE_MD]==Sign*(k ? Peak : D[k]) && isfinite(P.Trq_Est));
            if (k) CHECK(P.Cur.X[PE_MQ]==0);
            else CHECK(P.Cur.X[PE_MQ]>0 && NEAR(P.Cur.X[PE_MQ],sqrt((double)Peak*Peak-(double)D[k]*D[k])));
        }
        In=(Struct_Dq){Sign*Peak,0};
        CHECK(Cur_Cmd_Gen_Step(&Mtr,&Cfg,Bridge,0,0,0,&In,&P) && !P.is_Derated && !P.Cur.X[PE_MQ]);
        Bridge[0]=Bridge[1]=Standard;
    }
    const float Bad[]={NAN,INFINITY,-INFINITY};
    P.Trq_Est=7;
    for (int j=0;j<3;++j) {
        Struct_Dq In={Bad[j],1};
        CHECK(!Cur_Cmd_Gen_Step(&Mtr,&Cfg,Bridge,0,0,Bad[j],NULL,&P) && P.Trq_Est==7);
        CHECK(!Cur_Cmd_Gen_Step(&Mtr,&Cfg,Bridge,0,0,0,&In,&P) && P.Trq_Est==7);
        In=(Struct_Dq){0,Bad[j]};
        CHECK(!Cur_Cmd_Gen_Step(&Mtr,&Cfg,Bridge,0,0,0,&In,&P) && P.Trq_Est==7);
    }
    /* 02 号机按退磁界截断后的直轴值计算系数。 */
    Mtr.Np=5; Mtr.Psif=0.04f;
    Mtr.Inductance.X[PE_MD]=0.0025f; Mtr.Inductance.X[PE_MQ]=0.004f;
    const double K[]={0.6675,0.6,0.5325};
    for (int j=0;j<3;++j) {
        const Struct_Dq End={3.0f*(j-1),0};
        CHECK(Cur_Cmd_Gen_Step(&Mtr,&Cfg,Bridge,0,0,0,&End,&P) && NEAR(P.Trq_Factor,K[j]) && !P.is_Derated);
    }
    Cfg.Min_Dx=-1;
    const Struct_Dq In={-4,2};
    CHECK(Cur_Cmd_Gen_Step(&Mtr,&Cfg,Bridge,0,0,0,&In,&P));
    CHECK(P.is_Derated && P.Cur.X[PE_MD]==-1 && P.Cur.X[PE_MQ]==2 && NEAR(P.Trq_Factor,0.6225) && NEAR(P.Trq_Est,1.245));
    CHECK(Cur_Cmd_Gen_Range_Step(&Mtr,&Cfg,(Struct_Range){-3,0.93375f},Bridge,0,0,0,&In,&P));
    CHECK(P.is_Derated && P.Cur.X[PE_MD]==-1 && NEAR(P.Cur.X[PE_MQ],1.5) && NEAR(P.Trq_Est,0.93375));
    Cfg.Trq_Factor_Min=0.55f;
    CHECK(Cur_Cmd_Gen_Step(&Mtr,&Cfg,Bridge,0,0,1,NULL,&P) && NEAR(P.Trq_Factor,0.6));
    CHECK(!Cur_Cmd_Gen_Step(&Mtr,&Cfg,Bridge,0,0,0,&In,&P) && NEAR(P.Trq_Est,1));
    /* 两种电感顺序的最小系数分别出现在正、负端点。 */
    Mtr.Np=1; Mtr.Psif=0.25f;
    Cfg.Min_Dx=-3;
    const float Min[]={nextafterf(0.46875f,0),0.46875f,nextafterf(0.46875f,1)};
    for (int j=0;j<2;++j) {
        Mtr.Inductance.X[PE_MD]=j ? 0.0625f : 0.03125f;
        Mtr.Inductance.X[PE_MQ]=j ? 0.03125f : 0.0625f;
        for (int k=0;k<3;++k) {
            Cfg.Trq_Factor_Min=Min[k];
            float Factor=7;
            CHECK(Trq_Factor_Zero_Dx_Bind(&Mtr,&Cfg,3,&Factor)==(k==0));
            CHECK(Factor==(k ? 7 : 0.75f));
        }
    }
    Cfg.Min_Dx=-1; Cfg.Trq_Factor_Min=0.46875f;
    CHECK(Cur_Cmd_Gen_Step(&Mtr,&Cfg,Bridge,0,0,0,&In,&P) && P.Trq_Factor==0.65625f);
    return 0;
}

static int Test_Allocation(void)
{
    Struct_Mtr Mtr = Nominal_Mtr;
    Struct_Bridge Bridge_B[2] = {Standard,Standard};
    Struct_Cur_Cmd_Cfg Cur_Cmd_Cfg = {0};
    Cur_Cmd_Cfg.Trq_Lim = (Struct_Range){-3,3};
    Cur_Cmd_Cfg.Min_Dx = -3; Cur_Cmd_Cfg.Trq_Factor_Min = 0.01f;
    Struct_Cur_Point Point_P;
    /* 独立核算两组磁阻转矩，变换 d、q 符号并保留差模。 */
    for (int N=-1; N<=1; ++N) {
        const Struct_Axes Cur={{-2,(float)N,1,-2}};
        CHECK(NEAR(Trq_Est_Step(&Mtr,Cur),0.624*N+0.012));
        CHECK(isnan(Trq_Est_Step(NULL,Cur)));
    }
    float First=-1;
    CHECK(Trq_Factor_Zero_Dx_Bind(&Mtr,&Cur_Cmd_Cfg,0,&First) && NEAR(First,0.6));
    /* 48 V 历史反例、反转和超过稳态电压边界均采用零直轴换算。 */
    const float Omega_Elec[]={0,438.25f,438.34738f,460,-438.34738f,-460};
    for (int j=0;j<6;++j) {
        const float Sign=Omega_Elec[j]<0 ? -1.0f : 1.0f;
        CHECK(Cur_Cmd_Gen_Step(&Mtr,&Cur_Cmd_Cfg,Bridge_B,Omega_Elec[j],0,Sign*1.2f,NULL,&Point_P));
        CHECK(!Point_P.is_Derated && Point_P.Cur.X[PE_MD]==0 && NEAR(Point_P.Cur.X[PE_MQ],2*Sign));
        CHECK(NEAR(Point_P.Trq_Est,Sign*1.2) && !Point_P.Cur.X[PE_DD] && !Point_P.Cur.X[PE_DQ]);
    }
    /* 先回绕输入角会错误地放过超过 128 周的谐波新角。 */
    Struct_Cur_Cmd_Cfg Harm=Cur_Cmd_Cfg;
    Harm.Harm_Cnt=1;
    Harm.Harm_Omega_Elec_Max=100;
    Harm.Harm[0]=(Struct_Harm){2,0.25f,0};
    CHECK(Cur_Cmd_Gen_Step(&Mtr,&Harm,Bridge_B,0,PE_TAU_F,0,NULL,&Point_P));
    CHECK(NEAR(Point_P.Cur.X[PE_DD],0.25) && NEAR(Point_P.Cur.X[PE_DQ],0));
    CHECK(Cur_Cmd_Gen_Step(&Mtr,&Harm,Bridge_B,0,65*PE_TAU_F,0,NULL,&Point_P) && Point_P.is_Injection_Removed);
    CHECK(!Cur_Cmd_Gen_Step(&Mtr,&Cur_Cmd_Cfg,Bridge_B,0,INFINITY,0,NULL,&Point_P));
    Struct_Cur_Cmd_Cfg Full=Cur_Cmd_Cfg;
    Full.Harm_Cnt=PE_MAX_HARMONICS;
    Full.Harm_Omega_Elec_Max=100;
    for (int i=0;i<PE_MAX_HARMONICS;++i) Full.Harm[i].Order=6;
    CHECK(Cur_Cmd_Gen_Step(&Mtr,&Full,Bridge_B,0,0,1.2f,NULL,&Point_P) && NEAR(Point_P.Trq_Est,1.2));
    ++Full.Harm_Cnt;
    CHECK(!Cur_Cmd_Gen_Step(&Mtr,&Full,Bridge_B,0,0,1.2f,NULL,&Point_P));
    --Full.Harm_Cnt;
    Full.Harm[3].Amplitude=NAN;
    CHECK(!Cur_Cmd_Gen_Step(&Mtr,&Full,Bridge_B,0,0,1.2f,NULL,&Point_P));
    const Struct_Range Narrow = {-1,1};
    const Struct_Dq Outside = {0,2};
    CHECK(Cur_Cmd_Gen_Range_Step(&Mtr,&Cur_Cmd_Cfg,Narrow,Bridge_B,0,0,1.2f,NULL,&Point_P));
    CHECK(Point_P.is_Derated && NEAR(Point_P.Cur.X[PE_MQ],5.0/3) && NEAR(Point_P.Trq_Est,1));
    CHECK(Cur_Cmd_Gen_Range_Step(&Mtr,&Cur_Cmd_Cfg,Narrow,Bridge_B,0,0,0,&Outside,&Point_P));
    CHECK(Point_P.is_Derated && NEAR(Point_P.Cur.X[PE_MQ],5.0/3) && NEAR(Point_P.Trq_Est,1));
    CHECK(!Cur_Cmd_Gen_Range_Step(&Mtr,&Cur_Cmd_Cfg,(Struct_Range){-4,3},Bridge_B,0,0,0,NULL,&Point_P));
    CHECK(!Cur_Cmd_Gen_Range_Step(&Mtr,&Cur_Cmd_Cfg,(Struct_Range){1,2},Bridge_B,0,0,1,NULL,&Point_P));
    CHECK(Cur_Cmd_Gen_Range_Step(&Mtr,&Cur_Cmd_Cfg,Narrow,Bridge_B,0,0,-0.6f,NULL,&Point_P));
    CHECK(Cur_Cmd_Cfg.Trq_Lim.Low==-3 && Cur_Cmd_Cfg.Trq_Lim.High==3 && NEAR(Point_P.Trq_Est,-0.6));
    for (int N = -1; N <= 1; ++N) {
        CHECK(Cur_Cmd_Gen_Step(&Mtr,&Cur_Cmd_Cfg,Bridge_B,0,0,1.2f*N,NULL,&Point_P));
        CHECK(NEAR(Point_P.Cur.X[1],2*N) && NEAR(Point_P.Trq_Est,1.2*N));
    }
    Bridge_B[1].Cur_Peak_Max = 1.5f;
    CHECK(Cur_Cmd_Gen_Step(&Mtr,&Cur_Cmd_Cfg,Bridge_B,0,0,1.2f,NULL,&Point_P) &&
          Point_P.is_Derated && NEAR(Point_P.Trq_Est,0.9));
    Struct_Dq Direct = {0,2};
    CHECK(Cur_Cmd_Gen_Step(&Mtr,&Cur_Cmd_Cfg,Bridge_B,0,0,0,&Direct,&Point_P));
    CHECK(Point_P.is_Derated && Point_P.Cur.X[PE_MQ]==1.5f && NEAR(Point_P.Trq_Est,0.9));
    Bridge_B[1]=Standard;
    CHECK(Cur_Cmd_Gen_Step(&Mtr,&Cur_Cmd_Cfg,Bridge_B,2000,0,0,&Direct,&Point_P) && Point_P.Cur.X[PE_MQ]==2);
    Cur_Cmd_Cfg.Harm_Cnt = 1; Cur_Cmd_Cfg.Harm_Omega_Elec_Max = 200;
    Cur_Cmd_Cfg.Harm[0] = (Struct_Harm){2,0.2f,0};
    /* 正的差模附加转矩仅越过本拍上限，保留基波并撤销注入。 */
    Mtr.Inductance.X[PE_DD] = 0.01f;
    const Struct_Range At_Lim = {-3,1.2f};
    CHECK(Cur_Cmd_Gen_Range_Step(&Mtr,&Cur_Cmd_Cfg,At_Lim,Bridge_B,0,PE_PI_F/8,1.2f,NULL,&Point_P));
    CHECK(Point_P.is_Injection_Removed && Point_P.Cur.X[PE_DD]==0 && Point_P.Cur.X[PE_DQ]==0);
    CHECK(Cur_Cmd_Gen_Step(&Mtr,&Cur_Cmd_Cfg,Bridge_B,0,PE_PI_F/8,1.2f,NULL,&Point_P) && Point_P.Trq_Est>1.2f);
    CHECK(Cur_Cmd_Gen_Step(&Mtr,&Cur_Cmd_Cfg,Bridge_B,0,0,1.2f,NULL,&Point_P) && NEAR(Point_P.Cur.X[2],0.2));
    CHECK(Cur_Cmd_Gen_Step(&Mtr,&Cur_Cmd_Cfg,Bridge_B,0,PE_PI_F/4,1.2f,NULL,&Point_P) && NEAR(Point_P.Cur.X[3],0.2));
    Bridge_B[1].Cur_Peak_Max = 2.1f;
    CHECK(Cur_Cmd_Gen_Step(&Mtr,&Cur_Cmd_Cfg,Bridge_B,0,PE_PI_F/4,1.2f,NULL,&Point_P) && Point_P.is_Injection_Removed);
    CHECK(!Test_Allocation_Edges());
    CHECK(!Test_Cmd_Limits());
    return 0;
}

int Test_Case_Step(const char *Case_Name)
{
#if PE_UNIT_TEST
    if (!strcmp(Case_Name, "phase_coefficients")) return Test_Phs_Coefficients();
#endif
    if (!strcmp(Case_Name, "diagnostic")) return Test_Diag();
    if (!strcmp(Case_Name, "signal")) return Test_Signal();
    if (!strcmp(Case_Name, "transform")) return Test_Transform();
    if (!strcmp(Case_Name, "modulation")) return Test_Mod();
    if (!strcmp(Case_Name, "modulation_division")) return Test_Mod_Div();
    if (!strcmp(Case_Name, "current")) return Test_Cur();
    if (!strcmp(Case_Name, "allocation")) return Test_Allocation();
    return 2;
}
