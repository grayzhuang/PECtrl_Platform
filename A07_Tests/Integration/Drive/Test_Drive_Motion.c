/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file Test_Drive_Motion.c
 * @brief 运动估计、带速启动与速度分频测试。
 */

#include "Test_Drive_Internal.h"

/**
 * @brief 检查滑动窗口的机械角差及速度估计。
 *
 * 双精度连续机械角提供独立十拍端点。只在负下标处用零角，保护始终取真实相邻样本。
 */
static int Test_Motion_Window(void)
{
    const double Tau=6.283185307179586;
    Struct_Drive_Cfg Cfg=Product_Cfg_Default();
    Struct_Drive_Param Param[2];
    Cfg.e_Mtr=MTR_DTPPMSM_01;
    CHECK(ASW_Param_Build(&Cfg,1,&Param[0]));
    Cfg.e_Mtr=MTR_DTPPMSM_02;
    CHECK(ASW_Param_Build(&Cfg,2,&Param[1]));
    Struct_Motion_State S[2]={0};
    double Pos[2][181], First[2]={0}, Second[2]={0};
    for (uint32_t k=0;k<=180;++k) {
        for (int j=0;j<2;++j) {
            const double Step=j ? -0.09 : 0.024;
            Pos[j][k]=k ? Pos[j][k-1]+(k<=4 ? 0 : k<=75 ? Step : -Step) : j ? 0.01 : Tau-0.01;
            const float Mech=(float)(Pos[j][k]-floor(Pos[j][k]/Tau)*Tau);
            Struct_Motion M;
            CHECK(Motion_Fbk_Step(&S[j],&Param[j],Mech,k*100U,&M));
            CHECK(M.is_Spd_Ready==(k!=0));
            CHECK(fabs(M.Theta_Elec-fmod((4+j)*(double)Mech,Tau))<5e-6);
            if (k<=4) CHECK(!S[j].Spd_Prot);
            if (!k) { CHECK(!M.Spd && !M.Omega_Elec); continue; }
            const double Gap=k<10 ? atan2(sin(Pos[j][k]),cos(Pos[j][k])) : Pos[j][k]-Pos[j][k-10];
            const double Input=Gap*60000/Tau;
            First[j]=0.9529*First[j]+0.0471*Input;
            Second[j]=0.9529*Second[j]+0.0471*First[j];
            CHECK(fabs(M.Spd-Second[j])<0.005);
            CHECK(fabs(M.Omega_Elec-Second[j]*(4+j)*Tau/60)<0.003);
            if (k==60 || k==120) {
                Struct_Motion_State Before;
                memcpy(&Before,&S[j],sizeof Before);
                Struct_Motion Bad={-1,-2,-3,false};
                CHECK(!Motion_Fbk_Step(&S[j],&Param[j],Mech,k*100U+200U,&Bad));
                CHECK(!Motion_Fbk_Step(&S[j],&Param[j],(float)fmod(Mech+3.1,Tau),k*100U+100U,&Bad));
                CHECK(!memcmp(&Before,&S[j],sizeof Before));
                CHECK(Bad.Theta_Elec==-1 && Bad.Spd==-2 && Bad.Omega_Elec==-3 && !Bad.is_Spd_Ready);
            }
        }
    }
    return 0;
}

/**
 * @brief 以正反向 17 码变化核对滑窗占位、跨零速度方向、时标回绕与保护速度首值。
 *
 * 17 码阶跃检验物理量、固定窗、时标回绕和独立保护。
 */
int Test_Motion_Feedback(void)
{
    CHECK(!Test_Motion_Window());
    const Struct_Drive_Cfg Cfg_C=Product_Cfg_Default();
    Struct_Drive_Param Param;
    CHECK(ASW_Param_Build(&Cfg_C,1,&Param));
    const float Gap=17.0f*(PE_TAU_F/4096.0f);
    for (int Sign=-1; Sign<=1; Sign+=2) {
        Struct_Motion_State History={0};
        Struct_Motion Motion;
        const float Start=Sign>0 ? 0 : Gap, End=Sign>0 ? Gap : 0;
        CHECK(Motion_Fbk_Step(&History,&Param,Start,UINT32_MAX-49U,&Motion) && !Motion.is_Spd_Ready);
        CHECK(Motion_Fbk_Step(&History,&Param,End,50,&Motion) && Motion.is_Spd_Ready);
        CHECK(fabs(History.Spd_Prot-Sign*2490.234375)<0.001);
        /* 正阶跃从本拍进入滑窗。反向用例的非零首角到第十拍才成为差分端点。 */
        const double First=Sign>0 ? 0.552436084 : 0;
        CHECK(fabs(Motion.Spd-First)<0.00001 && fabs(Motion.Omega_Elec-First*4*0.10471975512)<0.00001);
        CHECK(!Motion_Fbk_Step(&History,&Param,End,50,&Motion));
        CHECK(Motion_Fbk_Step(&History,&Param,End,150,&Motion) && Motion.is_Spd_Ready);
        CHECK(fabs(Motion.Spd-(Sign>0 ? 1.605268773 : 0))<0.00001);
        CHECK(fabs(History.Spd_Prot-Sign*2490.234375*exp(-0.5))<0.001);
        if (Sign<0) {
            for (uint32_t k=3;k<=10;++k) {
                CHECK(Motion_Fbk_Step(&History,&Param,End,k*100U-50U,&Motion));
                CHECK(fabs(Motion.Spd-(k==10 ? -0.552436084 : 0))<0.00001);
            }
        }
    }

    Struct_Motion_State State={0};
    Struct_Motion Motion={0};
    CHECK(!Motion_Fbk_Step(&State,&Param,-0.001f,0,&Motion) && !Motion_Fbk_Step(&State,&Param,PE_TAU_F,0,&Motion));
    Struct_Drive_Cfg Cfg=Cfg_C;
    Cfg.Theta_Elec_Offs=128*PE_TAU_F;
    CHECK(ASW_Param_Build(&Cfg,1,&Param) && !Motion_Fbk_Step(&State,&Param,1,0,&Motion) && !State.is_Pos_Seen);
    Cfg.Theta_Elec_Offs=0;
    Cfg.Spd_Prot_Fil_Tau=1e-7f;
    CHECK(ASW_Param_Build(&Cfg,1,&Param) && Param.Spd_Prot_Fil_Coff==1);
    CHECK(Motion_Fbk_Step(&State,&Param,0,0,&Motion) && Motion_Fbk_Step(&State,&Param,0.01f,100,&Motion));
    CHECK(Motion_Fbk_Step(&State,&Param,0.01f,200,&Motion) && Motion.is_Spd_Ready && State.Spd_Prot==0);
    CHECK(fabs(Motion.Spd-0.615572083)<0.00001);

    /* 1 ms 的正反跨零只核相邻真实位置、保护首值及拒绝条件。 */
    Cfg = Product_Cfg_Default();
    Cfg.PWM_Period = 1000; Cfg.Spd_Div = 1; Cfg.Spd_Phase = 0;
    CHECK(ASW_Param_Build(&Cfg,1,&Param));
    for (int Sign=-1; Sign<=1; Sign+=2) {
        Struct_Motion_State Across={0};
        const float A=359*PE_PI_F/180, B=PE_PI_F/180;
        const float Start=Sign>0 ? A : B, End=Sign>0 ? B : A;
        CHECK(Motion_Fbk_Step(&Across,&Param,Start,0,&Motion) && !Motion.is_Spd_Ready);
        CHECK(Motion_Fbk_Step(&Across,&Param,End,1000,&Motion) && Motion.is_Spd_Ready);
        CHECK(fabs(Across.Spd_Prot-Sign*333.333333)<0.01);
        CHECK(!Motion_Fbk_Step(&Across,&Param,End,1000,&Motion));
        CHECK(!Motion_Fbk_Step(&Across,&Param,Start>End ? End+PE_PI_F : End-PE_PI_F,2000,&Motion));
    }
    return 0;
}

/* 工程量帧。120 ms 后给出自检完成，再经历两个速度到期拍。 */
enum { Moving_Init=1200, Moving_Stop=Moving_Init+20 };

/**
 * @brief 比较带速停机与故障退出后的重启反馈。
 *
 * 从停机前一拍的同一提交状态分叉。正常停机保留反馈，失样复位后重新等待。
 *
 * @param[in]  Running  停机前的运行实例，测试在副本上执行
 * @param[in]  Ang      停机前的机械角，rad
 * @param[in]  Sign     机械旋转方向，正转取 1，反转取 -1
 * @param[in]  First    首次速度调节后的斜坡值，r/min
 * @param[in]  is_Flt   是否通过故障退出运行
 *
 * @return 检查通过返回 0，断言失败返回非零值。
 */
static int Test_Moving_Restart(const Struct_Drive_RTE *Running, double Ang, float Sign,
                               float First, bool is_Flt)
{
    const uint32_t Stop=Moving_Stop, Resume=Stop+(is_Flt ? Moving_Init : 0);
    const double Tau=6.283185307179586;
    Struct_Drive_RTE RTE=*Running;
    Struct_Drive_Out Out;
    for (uint32_t k=Stop;k<=Resume+10;++k) {
        Struct_Drive_In In=Test_Frame(&RTE,k);
        Ang+=Sign*0.002;
        In.Theta_Mech=(float)(Ang-floor(Ang/Tau)*Tau);
        In.is_Self_Test_OK=!is_Flt || k<=Stop+2 || k>=Resume+2;
        In.Drive_Cmd.e_Src=PE_SPEED;
        In.Drive_Cmd.Target=-Sign*1000;
        In.Drive_Cmd.is_Enb=k>=Resume+(is_Flt ? 5U : 1U);
        if (is_Flt) {
            In.is_Pos_Valid=k!=Stop;
            In.Drive_Cmd.is_Rst=In.is_Rst_Authorized=k==Stop+2;
        }
        const float Old=RTE.Drive.Motion.Spd_Ctrl_Fil_2.Value;
        const float Old_Prot=RTE.Drive.Motion.Spd_Prot;
        CHECK(Test_Step(&RTE,In,&Out)==PE_OK);
        const Struct_Spd_State *State=&RTE.Drive.Ctrl.Spd;
        CHECK(Out.is_Spd_Ctrl_Called==(k==Resume+9));
        if (k<Resume+9) {
            CHECK(!State->is_Valid && !State->Spd_Ramp && !State->Integral && !RTE.Drive.Ctrl.is_Cur_Cmd_Published);
            CHECK(!Out.Cur_Cmd.is_Valid && !Out.Gate_Req.is_Valid);
            if (!is_Flt) continue;
            if (k>=Stop+2 && k<Resume+2) CHECK(Out.e_Mode==PE_INIT && !Out.Flt);
            if (k==Stop) {
                CHECK(Out.e_Mode==PE_FAILURE && Out.Flt==PE_F_MOTION);
                CHECK(!RTE.Drive.Motion.is_Pos_Seen && !RTE.Drive.Motion.Index && !RTE.Drive.Motion.Time);
                CHECK(!RTE.Drive.Motion.Spd_Prot && !RTE.Drive.Motion.Spd_Ctrl_Fil_1 &&
                      !RTE.Drive.Motion.Spd_Ctrl_Fil_2.is_Valid && !RTE.Drive.Motion.Spd_Ctrl_Fil_2.Value);
                for (int i=0;i<10;++i) CHECK(!RTE.Drive.Motion.Theta_Mech[i]);
            }
            if (k==Stop+1) CHECK(!Out.Motion.is_Spd_Ready && !Out.Motion.Spd && !Out.Motion.Omega_Elec);
            if (k==Stop+2) CHECK(Out.Motion.is_Spd_Ready && fabsf(RTE.Drive.Motion.Spd_Prot-Sign*190.98593f)<0.04f);
        } else if (k==Resume+9) {
            CHECK(Out.Spd_Fbk==Old && Out.Gate_Req.is_Valid && !Out.Flt);
            CHECK(fabsf(Old)>100 && fabsf(Old_Prot-First)>250 && State->Spd_Ramp==Old-Sign*10);
            CHECK(fabsf(Old-Sign*(is_Flt ? 190.98593f : 554.51755f))<0.02f);
            CHECK(NEAR(State->Integral,-Sign*0.01f));
        } else CHECK(State->is_Valid && State->Evt==Resume+9 && Out.Gate_Req.is_Valid);
    }
    return 0;
}

/**
 * @brief 检查指定旋转方向下的带速启动。
 *
 * @param[in]  Sign  机械旋转方向，正转取 1，反转取 -1
 *
 * @return 检查通过返回 0，断言失败返回非零值。
 */
static int Test_Moving_Start(float Sign)
{
    const uint32_t Init=Moving_Init;
    const double Tau=6.283185307179586;
    Struct_Drive_Cfg Cfg=Product_Cfg_Default();
    Cfg.Startup_Timeout=150000;
    Struct_Drive_RTE RTE;
    Struct_Drive_Out Out;
    CHECK(Drive_RTE_Init(&RTE,&Cfg,1,0,1)==PE_OK);
    double Ang=2;
    float First=0;
    for (uint32_t k=0;k<Moving_Stop;++k) {
        Struct_Drive_In In=Test_Frame(&RTE,k);
        Ang+=Sign*(k<Init+9 ? Tau/1000 : 0.004);
        In.Theta_Mech=(float)(Ang-floor(Ang/Tau)*Tau);
        In.is_Self_Test_OK=k>=Init;
        In.Drive_Cmd.e_Src=PE_SPEED;
        In.Drive_Cmd.Target=Sign*1000;
        In.Drive_Cmd.is_Enb=k>=Init+3;
        const float Old=RTE.Drive.Motion.Spd_Ctrl_Fil_2.Value;
        const float Old_Prot=RTE.Drive.Motion.Spd_Prot;
        CHECK(Test_Step(&RTE,In,&Out)==PE_OK);
        const Struct_Spd_State *State=&RTE.Drive.Ctrl.Spd;
        CHECK(Out.is_Spd_Ctrl_Called==(k==Init+9 || k==Init+19));
        if (Out.is_Spd_Ctrl_Called) CHECK(Out.Spd_Fbk==Old && Out.Gate_Req.is_Valid && !Out.Flt);
        if (k<Init+9) {
            CHECK(!State->is_Valid && !State->Spd_Ramp && !State->Integral && !RTE.Drive.Ctrl.is_Cur_Cmd_Published);
            CHECK(!Out.Cur_Cmd.is_Valid && !Out.Gate_Req.is_Valid);
            if (k<Init) CHECK(Out.e_Mode==PE_INIT && !Out.Flt);
        } else if (k==Init+9) {
            /* 分段恒速下，十拍输入用两段各自所占间隔数加权，再独立递推两级低通。 */
            CHECK(fabsf(Old-Sign*600)<0.02f && fabsf(Out.Motion.Spd-Sign*599.95163f)<0.02f);
            CHECK(fabsf(RTE.Drive.Motion.Spd_Prot-Old_Prot)>50);
            First=Old+Sign*10;
            CHECK(State->Spd_Ramp==First && NEAR(State->Integral,Sign*0.01f));
        } else if (k<Init+19) CHECK(State->Spd_Ramp==First && State->Evt==Init+9);
        else {
            CHECK(State->Spd_Ramp==First+Sign*10 && fabsf(Old_Prot-First)>100);
            CHECK(fabsf(Old-Sign*591.37729f)<0.02f && fabsf(Out.Motion.Spd-Sign*589.09139f)<0.02f);
        }
    }
    CHECK(!Test_Moving_Restart(&RTE,Ang,Sign,First,false));
    CHECK(!Test_Moving_Restart(&RTE,Ang,Sign,First,true));
    return 0;
}

/**
 * @brief 让速度任务跨过分频边界，比较到期拍使用的反馈与中间拍保持的转矩，并核对带速重启。
 *
 * 带速与复位走完整等待。零初角短序列只核速度调度、保持及入口限幅。
 */
int Test_Spd(void)
{
    Struct_Drive_RTE RTE;
    Struct_Drive_Out Out;
    Struct_Drive_Cfg Cfg = Product_Cfg_Default();
    CHECK(!Test_Moving_Start(1) && !Test_Moving_Start(-1));
    Cfg.Spd_Rate = 200000;
    Cfg.Trq_Rate = 10000;
    CHECK(Drive_RTE_Init(&RTE,&Cfg,1,0,1)==PE_OK);
    Struct_Drive_In In = Test_Frame(&RTE,0);
    Struct_Spd_State State = {0};
    In.Drive_Cmd.Target = 120;
    CHECK(Spd_Ctrl_Step(&State,Param_Active_Get(&RTE),&In,Cfg.Cur_Cmd_Cfg.Trq_Lim,100) && NEAR(State.Trq_Cmd,1));
    CHECK(NEAR(State.Integral,0.02) && State.Spd_Ramp==120);
    CHECK(Spd_Ctrl_Step(&State,Param_Active_Get(&RTE),&In,(Struct_Range){0,0},100));
    CHECK(State.Trq_Cmd==0 && State.is_Limited && NEAR(State.Integral,0.02));
    CHECK(!Spd_Ctrl_Step(&State,Param_Active_Get(&RTE),&In,Cfg.Cur_Cmd_Cfg.Trq_Lim,NAN) && State.Spd_Ramp==120);
    State.Trq_Ramp = 6;
    float Trq;
    CHECK(Trq_Cmd_Step(&State,Param_Active_Get(&RTE),Cfg.Cur_Cmd_Cfg.Trq_Lim,6,&Trq) && Trq==3);
    CHECK(!Trq_Cmd_Step(&State,Param_Active_Get(&RTE),(Struct_Range){1,3},2,&Trq));
    for (uint32_t k=0; k<=20; ++k) {
        In = Test_Frame(&RTE,k); In.Drive_Cmd.e_Src = PE_SPEED; In.Drive_Cmd.Target = 10;
        CHECK(Test_Step(&RTE,In,&Out)==PE_OK && !Out.Flt);
        CHECK(Out.is_Spd_Ctrl_Called==(k==9 || k==19));
        CHECK(Out.Gate_Req.is_Valid==(k>=9));
        if (k>=19) CHECK(Out.Cur_Cmd.Origin==19 && Out.Cur_Cmd.Evt==k);
    }
    return 0;
}
