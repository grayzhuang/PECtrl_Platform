/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file Test_PWM_Mod.c
 * @brief 双桥 PWM 调制、数值边界及占空比测试。
 *
 * @note 无参 int 检查函数以 0 表示通过，非零表示失败。
 */

#include "Test_Ctrl_Lib_Internal.h"
#include <float.h>

/** @brief 交换两桥母线电压，核对限幅位和比例随桥别互换，再检查非对称窗口的逐相修正。 */
int Test_Mod(void)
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

/**
 * @brief 用跨度临界值和单精度端点区分母线下限、跨度缩放和舍入后占空比裁剪。
 *
 * 比例按物理量核对。C 相末位和修正标志使用独立的 PC 单精度参考。
 */
int Test_Mod_Div(void)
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
