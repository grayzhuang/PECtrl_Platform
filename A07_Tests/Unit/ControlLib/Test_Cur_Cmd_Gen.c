/* SPDX-License-Identifier: Apache-2.0 */
#include "Test_Ctrl_Lib_Internal.h"
#include <float.h>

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
    CHECK(!Cur_Cmd_Gen_Range_Step(&Mtr,&Cur_Cmd_Cfg,Cur_Cmd_Cfg.Trq_Lim,Bridge_B,0,0,0,NULL,NULL));
    CHECK(!Cur_Cmd_Gen_Range_Step(&Mtr,NULL,Valid.Trq_Lim,Bridge_B,0,0,0,NULL,&Point));
#if PE_UNIT_TEST
    CHECK(!Cur_Cmd_Gen_Step(&Mtr,NULL,Bridge_B,0,0,0,NULL,&Point));
#endif
    CHECK(!Cur_Cmd_Gen_Range_Step(&Mtr,&Cur_Cmd_Cfg,Cur_Cmd_Cfg.Trq_Lim,NULL,0,0,0,NULL,&Point));
    CHECK(!Cur_Cmd_Gen_Range_Step(&Mtr,&Cur_Cmd_Cfg,Cur_Cmd_Cfg.Trq_Lim,Bridge_B,NAN,0,0,NULL,&Point));
    CHECK(!Cur_Cmd_Gen_Range_Step(NULL,&Cur_Cmd_Cfg,Cur_Cmd_Cfg.Trq_Lim,Bridge_B,0,0,0,NULL,&Point));
    const Struct_Range Trq_Lim[]={{-1,-0.1f},{-1,4},{1,-1}};
    for (int k=0;k<3;++k)
        CHECK(!Cur_Cmd_Gen_Range_Step(&Mtr,&Cur_Cmd_Cfg,Trq_Lim[k],Bridge_B,0,0,-2,NULL,&Point));
    Mtr.Psif=FLT_MAX;
    CHECK(!Trq_Factor_Zero_Dx_Bind(&Mtr,&Cur_Cmd_Cfg,0,&Factor) && Factor==7);
    CHECK(!Cur_Cmd_Gen_Range_Step(&Mtr,&Cur_Cmd_Cfg,Cur_Cmd_Cfg.Trq_Lim,Bridge_B,0,0,0,NULL,&Point));
    Mtr.Psif=0.0001f;
    Struct_Dq Direct={0,-2};
    CHECK(!Cur_Cmd_Gen_Range_Step(&Mtr,&Cur_Cmd_Cfg,Cur_Cmd_Cfg.Trq_Lim,Bridge_B,0,0,0,NULL,&Point));
    CHECK(!Cur_Cmd_Gen_Range_Step(&Mtr,&Cur_Cmd_Cfg,Cur_Cmd_Cfg.Trq_Lim,Bridge_B,0,0,0,&Direct,&Point));
    Mtr=Nominal_Mtr;
    Struct_Cur_Point Limited;
    const Struct_Range Narrow={-1,1};
    CHECK(Cur_Cmd_Gen_Range_Step(&Mtr,&Cur_Cmd_Cfg,Narrow,Bridge_B,0,0,-2,NULL,&Limited));
    CHECK(Limited.is_Derated && NEAR(Limited.Cur.X[PE_MQ],-5.0/3) && NEAR(Limited.Trq_Est,-1));
    CHECK(Cur_Cmd_Gen_Range_Step(&Mtr,&Cur_Cmd_Cfg,Narrow,Bridge_B,0,0,0,&Direct,&Limited));
    CHECK(Limited.is_Derated && NEAR(Limited.Cur.X[PE_MQ],-5.0/3) && NEAR(Limited.Trq_Est,-1));
    Direct.Dx=-4;
    CHECK(Cur_Cmd_Gen_Range_Step(&Mtr,&Cur_Cmd_Cfg,Cur_Cmd_Cfg.Trq_Lim,Bridge_B,0,0,0,&Direct,&Limited));
    CHECK(Limited.is_Derated && Limited.Cur.X[PE_MD]==-3 && Limited.Cur.X[PE_MQ]==0);
    Direct.Dx=-2;
    Mtr.Inductance.X[PE_MQ]=FLT_MAX;
    CHECK(!Cur_Cmd_Gen_Range_Step(&Mtr,&Cur_Cmd_Cfg,Cur_Cmd_Cfg.Trq_Lim,Bridge_B,0,0,0,&Direct,&Point));
    Mtr=Nominal_Mtr; Cur_Cmd_Cfg=Valid;
    Bridge_B[1].Cur_Peak_Max=0;
    CHECK(!Cur_Cmd_Gen_Range_Step(&Mtr,&Cur_Cmd_Cfg,Cur_Cmd_Cfg.Trq_Lim,Bridge_B,0,0,0,NULL,&Point));
    Bridge_B[1].Cur_Peak_Max=1e19f;
    CHECK(!Cur_Cmd_Gen_Range_Step(&Mtr,&Cur_Cmd_Cfg,Cur_Cmd_Cfg.Trq_Lim,Bridge_B,0,0,0,NULL,&Point));
    CHECK(Point.Trq_Est==7);
    /* 大转矩和反向转矩均限于较小桥峰值。旧投影无解的速度不影响基波。 */
    Bridge_B[1]=Standard;
    Cur_Cmd_Cfg.Trq_Lim.High=FLT_MAX;
    CHECK(Cur_Cmd_Gen_Range_Step(&Mtr,&Cur_Cmd_Cfg,Cur_Cmd_Cfg.Trq_Lim,Bridge_B,0,0,FLT_MAX,NULL,&Point));
    CHECK(Point.is_Derated && Point.Cur.X[PE_MQ]==3 && NEAR(Point.Trq_Est,1.8));
    Cur_Cmd_Cfg=Valid;
    Bridge_B[0].Cur_Peak_Max=1;
    CHECK(Cur_Cmd_Gen_Range_Step(&Mtr,&Cur_Cmd_Cfg,Cur_Cmd_Cfg.Trq_Lim,Bridge_B,2000,0,-1,NULL,&Point));
    CHECK(Point.is_Derated && Point.Cur.X[PE_MQ]==-1 && NEAR(Point.Trq_Est,-0.6));
    Bridge_B[0]=Standard;
    Cur_Cmd_Cfg.Harm_Cnt=1; Cur_Cmd_Cfg.Harm[0]=Harm; Cur_Cmd_Cfg.Harm_Omega_Elec_Max=1;
    Direct=(Struct_Dq){0,1};
    CHECK(Cur_Cmd_Gen_Range_Step(&Mtr,&Cur_Cmd_Cfg,Cur_Cmd_Cfg.Trq_Lim,Bridge_B,0,0,0,&Direct,&Point) && !Point.Cur.X[PE_DD]);
    CHECK(Cur_Cmd_Gen_Range_Step(&Mtr,&Cur_Cmd_Cfg,Cur_Cmd_Cfg.Trq_Lim,Bridge_B,2,0,1.2f,NULL,&Point) && Point.is_Injection_Removed);
    CHECK(NEAR(Point.Cur.X[PE_MQ],2) && Point.Cur.X[PE_DD]==0 && Point.Cur.X[PE_DQ]==0);
    Cur_Cmd_Cfg.Min_Dx=-0.5f;
    CHECK(Cur_Cmd_Gen_Range_Step(&Mtr,&Cur_Cmd_Cfg,Cur_Cmd_Cfg.Trq_Lim,Bridge_B,0,0,0,NULL,&Point) && Point.is_Injection_Removed);
    Cur_Cmd_Cfg.Min_Dx=-3; Cur_Cmd_Cfg.Trq_Lim.Low=0; Cur_Cmd_Cfg.Harm[0].Theta_Offs=PE_PI_F/4;
    CHECK(Cur_Cmd_Gen_Range_Step(&Mtr,&Cur_Cmd_Cfg,Cur_Cmd_Cfg.Trq_Lim,Bridge_B,0,0,0,NULL,&Point) && Point.is_Injection_Removed);
    Cur_Cmd_Cfg.Harm[0].Amplitude=1e22f;
    CHECK(Cur_Cmd_Gen_Range_Step(&Mtr,&Cur_Cmd_Cfg,Cur_Cmd_Cfg.Trq_Lim,Bridge_B,0,0,0,NULL,&Point) && Point.is_Injection_Removed);
    Cur_Cmd_Cfg.Harm_Cnt=2;
    Cur_Cmd_Cfg.Harm[0]=Cur_Cmd_Cfg.Harm[1]=(Struct_Harm){1,FLT_MAX,0};
    CHECK(Cur_Cmd_Gen_Range_Step(&Mtr,&Cur_Cmd_Cfg,Cur_Cmd_Cfg.Trq_Lim,Bridge_B,0,0,0,NULL,&Point) && Point.is_Injection_Removed);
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
#if PE_UNIT_TEST
        CHECK(Cur_Cmd_Gen_Step(&Mtr,&Cfg,Bridge,0,0,4.0f*Sign,NULL,&P));
        CHECK(P.is_Derated && P.Cur.X[PE_MQ]==3*Sign && NEAR(P.Trq_Est,1.8*Sign));
        /* 配置限矩比峰值约束更紧，区分正、负两个端点。 */
        Struct_Cur_Cmd_Cfg Bounded=Cfg;
        Bounded.Trq_Lim=Tight;
        CHECK(Cur_Cmd_Gen_Step(&Mtr,&Bounded,Bridge,0,0,2.0f*Sign,NULL,&P));
        CHECK(P.is_Derated && NEAR(P.Cur.X[PE_MQ],Expected) && NEAR(P.Trq_Est,0.6*Expected));
#endif
        CHECK(Cur_Cmd_Gen_Range_Step(&Mtr,&Cfg,Cfg.Trq_Lim,Bridge,0,0,4.0f*Sign,NULL,&P));
        CHECK(P.is_Derated && P.Cur.X[PE_MQ]==3*Sign && NEAR(P.Trq_Est,1.8*Sign));
        CHECK(Cur_Cmd_Gen_Range_Step(&Mtr,&Cfg,Tight,Bridge,0,0,2.0f*Sign,NULL,&P));
        CHECK(P.is_Derated && NEAR(P.Cur.X[PE_MQ],Expected) && NEAR(P.Trq_Est,0.6*Expected));
        const float Magnitude[]={nextafterf(3,0),3,nextafterf(3,4),3.1f,FLT_MAX};
        for (int k=0;k<5;++k) {
            const Struct_Dq In={0,Sign*Magnitude[k]};
            CHECK(Cur_Cmd_Gen_Range_Step(&Mtr,&Cfg,Cfg.Trq_Lim,Bridge,0,0,NAN,&In,&P));
            CHECK(P.is_Derated==(k>=2) && P.Cur.X[PE_MQ]==(k>=2 ? Sign*3 : In.Qx));
            CHECK(In.Qx==Sign*Magnitude[k] && !P.Cur.X[PE_MD] && !P.Cur.X[PE_DD] && !P.Cur.X[PE_DQ]);
        }
        Struct_Dq In={-2,3.0f*Sign};
        CHECK(Cur_Cmd_Gen_Range_Step(&Mtr,&Cfg,Cfg.Trq_Lim,Bridge,0,0,0,&In,&P));
        CHECK(P.is_Derated && P.Cur.X[PE_MD]==-2 && NEAR(P.Cur.X[PE_MQ],Sign*sqrt(5.0)));
        CHECK(Cur_Cmd_Gen_Range_Step(&Mtr,&Cfg,Tight,Bridge,0,0,0,&In,&P));
        CHECK(P.is_Derated && P.Cur.X[PE_MD]==-2 && NEAR(P.Cur.X[PE_MQ],Expected) && NEAR(P.Trq_Est,0.6*Expected));
        CHECK(Cur_Cmd_Gen_Range_Step(&Mtr,&Cfg,Zero,Bridge,0,0,0,&In,&P));
        CHECK(P.is_Derated && P.Cur.X[PE_MD]==-2 && !P.Cur.X[PE_MQ] && !P.Trq_Est);
        In=(Struct_Dq){4.0f*Sign,-2.0f*Sign};
        CHECK(Cur_Cmd_Gen_Range_Step(&Mtr,&Cfg,Cfg.Trq_Lim,Bridge,0,0,0,&In,&P));
        CHECK(P.is_Derated && P.Cur.X[PE_MD]==3*Sign && !P.Cur.X[PE_MQ]);
        for (int j=0;j<2;++j) {
            Bridge[j].Cur_Peak_Max=1.5f;
            In=(Struct_Dq){0,3.1f*Sign};
            CHECK(Cur_Cmd_Gen_Range_Step(&Mtr,&Cfg,Cfg.Trq_Lim,Bridge,0,0,0,&In,&P));
            CHECK(P.is_Derated && P.Cur.X[PE_MQ]==1.5f*Sign && NEAR(P.Trq_Est,0.9*Sign));
            Bridge[j]=Standard;
        }
        /* 2.6 的单精度平方需要舍入。用双精度平方差独立核对两端及其相邻值。 */
        const float Peak=2.6f, D[]={nextafterf(Peak,0),Peak,nextafterf(Peak,3),FLT_MAX};
        Bridge[0].Cur_Peak_Max=Bridge[1].Cur_Peak_Max=Peak;
        for (int k=0;k<4;++k) {
            In=(Struct_Dq){D[k]*Sign,1};
            CHECK(Cur_Cmd_Gen_Range_Step(&Mtr,&Cfg,Cfg.Trq_Lim,Bridge,0,0,0,&In,&P));
            CHECK(P.is_Derated && P.Cur.X[PE_MD]==Sign*(k ? Peak : D[k]) && isfinite(P.Trq_Est));
            if (k) CHECK(P.Cur.X[PE_MQ]==0);
            else CHECK(P.Cur.X[PE_MQ]>0 && NEAR(P.Cur.X[PE_MQ],sqrt((double)Peak*Peak-(double)D[k]*D[k])));
        }
        In=(Struct_Dq){Sign*Peak,0};
        CHECK(Cur_Cmd_Gen_Range_Step(&Mtr,&Cfg,Cfg.Trq_Lim,Bridge,0,0,0,&In,&P) && !P.is_Derated && !P.Cur.X[PE_MQ]);
        Bridge[0]=Bridge[1]=Standard;
    }
    const float Bad[]={NAN,INFINITY,-INFINITY};
    P.Trq_Est=7;
    for (int j=0;j<3;++j) {
        Struct_Dq In={Bad[j],1};
        CHECK(!Cur_Cmd_Gen_Range_Step(&Mtr,&Cfg,Cfg.Trq_Lim,Bridge,0,0,Bad[j],NULL,&P) && P.Trq_Est==7);
        CHECK(!Cur_Cmd_Gen_Range_Step(&Mtr,&Cfg,Cfg.Trq_Lim,Bridge,0,0,0,&In,&P) && P.Trq_Est==7);
        In=(Struct_Dq){0,Bad[j]};
        CHECK(!Cur_Cmd_Gen_Range_Step(&Mtr,&Cfg,Cfg.Trq_Lim,Bridge,0,0,0,&In,&P) && P.Trq_Est==7);
    }
    /* 02 号机按退磁界截断后的直轴值计算系数。 */
    Mtr.Np=5; Mtr.Psif=0.04f;
    Mtr.Inductance.X[PE_MD]=0.0025f; Mtr.Inductance.X[PE_MQ]=0.004f;
    const double K[]={0.6675,0.6,0.5325};
    for (int j=0;j<3;++j) {
        const Struct_Dq End={3.0f*(j-1),0};
        CHECK(Cur_Cmd_Gen_Range_Step(&Mtr,&Cfg,Cfg.Trq_Lim,Bridge,0,0,0,&End,&P) && NEAR(P.Trq_Factor,K[j]) && !P.is_Derated);
    }
    Cfg.Min_Dx=-1;
    const Struct_Dq In={-4,2};
    CHECK(Cur_Cmd_Gen_Range_Step(&Mtr,&Cfg,Cfg.Trq_Lim,Bridge,0,0,0,&In,&P));
    CHECK(P.is_Derated && P.Cur.X[PE_MD]==-1 && P.Cur.X[PE_MQ]==2 && NEAR(P.Trq_Factor,0.6225) && NEAR(P.Trq_Est,1.245));
    CHECK(Cur_Cmd_Gen_Range_Step(&Mtr,&Cfg,(Struct_Range){-3,0.93375f},Bridge,0,0,0,&In,&P));
    CHECK(P.is_Derated && P.Cur.X[PE_MD]==-1 && NEAR(P.Cur.X[PE_MQ],1.5) && NEAR(P.Trq_Est,0.93375));
    Cfg.Trq_Factor_Min=0.55f;
    CHECK(Cur_Cmd_Gen_Range_Step(&Mtr,&Cfg,Cfg.Trq_Lim,Bridge,0,0,1,NULL,&P) && NEAR(P.Trq_Factor,0.6));
    CHECK(!Cur_Cmd_Gen_Range_Step(&Mtr,&Cfg,Cfg.Trq_Lim,Bridge,0,0,0,&In,&P) && NEAR(P.Trq_Est,1));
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
    CHECK(Cur_Cmd_Gen_Range_Step(&Mtr,&Cfg,Cfg.Trq_Lim,Bridge,0,0,0,&In,&P) && P.Trq_Factor==0.65625f);
    return 0;
}

int Test_Allocation(void)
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
        CHECK(Cur_Cmd_Gen_Range_Step(&Mtr,&Cur_Cmd_Cfg,Cur_Cmd_Cfg.Trq_Lim,Bridge_B,Omega_Elec[j],0,Sign*1.2f,NULL,&Point_P));
        CHECK(!Point_P.is_Derated && Point_P.Cur.X[PE_MD]==0 && NEAR(Point_P.Cur.X[PE_MQ],2*Sign));
        CHECK(NEAR(Point_P.Trq_Est,Sign*1.2) && !Point_P.Cur.X[PE_DD] && !Point_P.Cur.X[PE_DQ]);
    }
    /* 先回绕输入角会错误地放过超过 128 周的谐波新角。 */
    Struct_Cur_Cmd_Cfg Harm=Cur_Cmd_Cfg;
    Harm.Harm_Cnt=1;
    Harm.Harm_Omega_Elec_Max=100;
    Harm.Harm[0]=(Struct_Harm){2,0.25f,0};
    CHECK(Cur_Cmd_Gen_Range_Step(&Mtr,&Harm,Harm.Trq_Lim,Bridge_B,0,PE_TAU_F,0,NULL,&Point_P));
    CHECK(NEAR(Point_P.Cur.X[PE_DD],0.25) && NEAR(Point_P.Cur.X[PE_DQ],0));
    CHECK(Cur_Cmd_Gen_Range_Step(&Mtr,&Harm,Harm.Trq_Lim,Bridge_B,0,65*PE_TAU_F,0,NULL,&Point_P) && Point_P.is_Injection_Removed);
    CHECK(!Cur_Cmd_Gen_Range_Step(&Mtr,&Cur_Cmd_Cfg,Cur_Cmd_Cfg.Trq_Lim,Bridge_B,0,INFINITY,0,NULL,&Point_P));
    Struct_Cur_Cmd_Cfg Full=Cur_Cmd_Cfg;
    Full.Harm_Cnt=PE_MAX_HARMONICS;
    Full.Harm_Omega_Elec_Max=100;
    for (int i=0;i<PE_MAX_HARMONICS;++i) Full.Harm[i].Order=6;
    CHECK(Cur_Cmd_Gen_Range_Step(&Mtr,&Full,Full.Trq_Lim,Bridge_B,0,0,1.2f,NULL,&Point_P) && NEAR(Point_P.Trq_Est,1.2));
    ++Full.Harm_Cnt;
    CHECK(!Cur_Cmd_Gen_Range_Step(&Mtr,&Full,Full.Trq_Lim,Bridge_B,0,0,1.2f,NULL,&Point_P));
    --Full.Harm_Cnt;
    Full.Harm[3].Amplitude=NAN;
    CHECK(!Cur_Cmd_Gen_Range_Step(&Mtr,&Full,Full.Trq_Lim,Bridge_B,0,0,1.2f,NULL,&Point_P));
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
        CHECK(Cur_Cmd_Gen_Range_Step(&Mtr,&Cur_Cmd_Cfg,Cur_Cmd_Cfg.Trq_Lim,Bridge_B,0,0,1.2f*N,NULL,&Point_P));
        CHECK(NEAR(Point_P.Cur.X[1],2*N) && NEAR(Point_P.Trq_Est,1.2*N));
    }
    Bridge_B[1].Cur_Peak_Max = 1.5f;
    CHECK(Cur_Cmd_Gen_Range_Step(&Mtr,&Cur_Cmd_Cfg,Cur_Cmd_Cfg.Trq_Lim,Bridge_B,0,0,1.2f,NULL,&Point_P) &&
          Point_P.is_Derated && NEAR(Point_P.Trq_Est,0.9));
    Struct_Dq Direct = {0,2};
    CHECK(Cur_Cmd_Gen_Range_Step(&Mtr,&Cur_Cmd_Cfg,Cur_Cmd_Cfg.Trq_Lim,Bridge_B,0,0,0,&Direct,&Point_P));
    CHECK(Point_P.is_Derated && Point_P.Cur.X[PE_MQ]==1.5f && NEAR(Point_P.Trq_Est,0.9));
    Bridge_B[1]=Standard;
    CHECK(Cur_Cmd_Gen_Range_Step(&Mtr,&Cur_Cmd_Cfg,Cur_Cmd_Cfg.Trq_Lim,Bridge_B,2000,0,0,&Direct,&Point_P) && Point_P.Cur.X[PE_MQ]==2);
    Cur_Cmd_Cfg.Harm_Cnt = 1; Cur_Cmd_Cfg.Harm_Omega_Elec_Max = 200;
    Cur_Cmd_Cfg.Harm[0] = (Struct_Harm){2,0.2f,0};
    /* 正的差模附加转矩仅越过本拍上限，保留基波并撤销注入。 */
    Mtr.Inductance.X[PE_DD] = 0.01f;
    const Struct_Range At_Lim = {-3,1.2f};
    CHECK(Cur_Cmd_Gen_Range_Step(&Mtr,&Cur_Cmd_Cfg,At_Lim,Bridge_B,0,PE_PI_F/8,1.2f,NULL,&Point_P));
    CHECK(Point_P.is_Injection_Removed && Point_P.Cur.X[PE_DD]==0 && Point_P.Cur.X[PE_DQ]==0);
    CHECK(Cur_Cmd_Gen_Range_Step(&Mtr,&Cur_Cmd_Cfg,Cur_Cmd_Cfg.Trq_Lim,Bridge_B,0,PE_PI_F/8,1.2f,NULL,&Point_P) && Point_P.Trq_Est>1.2f);
    CHECK(Cur_Cmd_Gen_Range_Step(&Mtr,&Cur_Cmd_Cfg,Cur_Cmd_Cfg.Trq_Lim,Bridge_B,0,0,1.2f,NULL,&Point_P) && NEAR(Point_P.Cur.X[2],0.2));
    CHECK(Cur_Cmd_Gen_Range_Step(&Mtr,&Cur_Cmd_Cfg,Cur_Cmd_Cfg.Trq_Lim,Bridge_B,0,PE_PI_F/4,1.2f,NULL,&Point_P) && NEAR(Point_P.Cur.X[3],0.2));
    Bridge_B[1].Cur_Peak_Max = 2.1f;
    CHECK(Cur_Cmd_Gen_Range_Step(&Mtr,&Cur_Cmd_Cfg,Cur_Cmd_Cfg.Trq_Lim,Bridge_B,0,PE_PI_F/4,1.2f,NULL,&Point_P) && Point_P.is_Injection_Removed);
    CHECK(!Test_Allocation_Edges());
    CHECK(!Test_Cmd_Limits());
    return 0;
}
