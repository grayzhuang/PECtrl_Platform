/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file Test_Ctrl_Lib.c
 * @brief 信号处理、故障诊断测试和控制库用例分派。
 *
 * @note 无参 int 检查函数以 0 表示通过，非零表示失败。
 */

#include "Test_Intf.h"
#include "Test_Ctrl_Lib_Internal.h"
#include "Common/Diagnostic/Flt_Diag.h"
#include "Common/Diagnostic/Flt_Diag_Internal.h"
#include "Common/Filter/LPF.h"
#include "Common/Regulator/PI_Reg.h"
#include <float.h>

const Struct_Bridge Standard = {3,{0.1f,0.9f}};
const Struct_Mtr Nominal_Mtr = {0.1f,0.05f,{{0.002f,0.003f,0.001f,0.0015f}},4};

/** @brief 在阈值端点和计时回绕处切换新样本、保持与间断，逐拍核对确认和恢复资格。 */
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

/** @brief 对照双精度参考及边界输入，检查斜坡、低通与角度规约的结果及有效性。 */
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

/** @brief 按清单选择场景并返回首个失败结果。 */
int Test_Case_Step(const char *Case_Name)
{
    if (!strcmp(Case_Name, "phase_coefficients")) return Test_Phs_Coefficients();
    if (!strcmp(Case_Name, "diagnostic")) return Test_Diag();
    if (!strcmp(Case_Name, "signal")) return Test_Signal();
    if (!strcmp(Case_Name, "transform")) return Test_Transform();
    if (!strcmp(Case_Name, "modulation")) return Test_Mod();
    if (!strcmp(Case_Name, "modulation_division")) return Test_Mod_Div();
    if (!strcmp(Case_Name, "current")) return Test_Cur();
    if (!strcmp(Case_Name, "allocation")) return Test_Allocation();
    return 2;
}
