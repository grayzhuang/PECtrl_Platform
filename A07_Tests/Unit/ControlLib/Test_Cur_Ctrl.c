/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file Test_Cur_Ctrl.c
 * @brief 四轴电流调节、解耦及积分候选测试。
 *
 * @note 无参 int 检查函数以 0 表示通过，非零表示失败。
 */

#include "Test_Ctrl_Lib_Internal.h"
#include <float.h>

/** @brief 分别对照四轴独立预期，区分 PI 裁剪、前馈叠加和末轴失败时整组候选的保留行为。 */
int Test_Cur(void)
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
    CHECK(Cur_Ctrl_By_Ref_Step(&Nominal_Mtr,&Gain,&Zero,&Fbk,0,&Zero,&Reg));
    CHECK(Reg.Volt_Cmd.X[3]==-1 && NEAR(Reg.Integral_Cand.X[3],-0.1));
    Struct_Dq Dq[2];
    CHECK(iTransCmdm(&Reg.Volt_Cmd,Dq) && Dq[0].Qx==1 && Dq[1].Qx==-1);
    Struct_Cur_Reg Cand;
    Gain.is_Decouple = true;
    const Struct_Axes Actual={{-1,2,1,-2}}, Initial={{4,-0.5f,1,0}};
    const double Volt_PI_Pre_Sat[4]={6,-4.5,-1,4}, Volt_Cmd[4]={4.4,0.3,-0.7,4.1}, Integral_Cand[4]={4,-0.9,0.8,0.4};
    /* 引用入口和已构建组各自与独立预期比较，避免共同的计算错误被掩盖。 */
    CHECK(Cur_Ctrl_Prepared_Step(&Nominal_Mtr,&Gain,&Zero,&Actual,100,&Initial,&Cand));
    CHECK(Cur_Ctrl_By_Ref_Step(&Nominal_Mtr,&Gain,&Zero,&Actual,100,&Initial,&Reg));
    const Struct_Cur_Reg *Results[]={&Cand,&Reg};
    for (int i=0;i<2;++i) {
        const Struct_Cur_Reg *Result=Results[i];
        CHECK(Result->PI_Lim_Mask==1);
        for (int j=0;j<PE_AXES;++j) {
            CHECK(NEAR(Result->Volt_PI_Pre_Sat.X[j],Volt_PI_Pre_Sat[j]));
            CHECK(NEAR(Result->Integral_Cand.X[j],Integral_Cand[j]));
            CHECK(NEAR(Result->Volt_Ff.X[j],Ref[j]) && NEAR(Result->Volt_Cmd.X[j],Volt_Cmd[j]));
        }
    }
    /* 仅差模 q 轴反馈非零，区分磁链前馈、交叉耦合与 PI 输出。 */
    CHECK(Cur_Ctrl_By_Ref_Step(&Nominal_Mtr,&Gain,&Zero,&Fbk,100,&Zero,&Cand));
    CHECK(!Cand.PI_Lim_Mask);
    const float Expected_Ff[]={0,5,-0.075f,0}, Expected_Cmd[]={0,5,-0.075f,-1};
    for (int j=0;j<PE_AXES;++j) {
        CHECK(Cand.Volt_PI_Pre_Sat.X[j]==(j==PE_DQ ? -1 : 0));
        CHECK(NEAR(Cand.Integral_Cand.X[j],j==PE_DQ ? -0.1f : 0));
        CHECK(NEAR(Cand.Volt_Ff.X[j],Expected_Ff[j]) && NEAR(Cand.Volt_Cmd.X[j],Expected_Cmd[j]));
    }
    CHECK(!Cur_Ctrl_By_Ref_Step(&Nominal_Mtr,&Gain,&Zero,NULL,0,&Zero,&Cand));
    /* 最后一轴失败，前面三轴的候选也不得交付。 */
    Cand.Integral_Cand = (Struct_Axes){{1,2,3,4}};
    Gain.Kp.X[3] = NAN;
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
