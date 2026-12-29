/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file Test_Drive_Limits.c
 * @brief 应用层斜坡、限矩与电机控制阶段测试。
 *
 * @note 无参 int 检查函数以 0 表示通过，非零表示失败。
 */

#include "Drive_Ctrl.h"
#include "Test_Intf.h"
#include <float.h>

/* 单元调用方提供本拍输入和已就绪的运动量，无需板级配置、采样或 RTE 启动。 */
static const Struct_Drive_In Frame={
    .Inst=1,.Evt=4,.Sample=4,.Now=400,.Ver=1,
    .Time={400,{400,400},450,{500,500},5,1},
    .Cur_Phs_Valid_Mask=63,.Dc_Bus_Volt_Valid_Mask=3,.Dc_Bus_Volt_Meas={48,48},
    .Drive_Cmd={.Sequence=4,.Time=400,.Owner=1,.is_Valid=true,.is_Enb=true,
          .e_Src=PE_TORQUE,.Trq_Lim={-3,3}}
};

/** @brief 分开构造单拍更新溢出和目标差值溢出，核对拒绝后旧斜坡与输出写点。 */
static int Test_Ramp_Limits(void)
{
    /* 1 s 周期只用于构造可表示的极大步长，不属于 F28335 的定时范围。 */
    Struct_Drive_Cfg Cfg=Product_Cfg_Default();
    Cfg.PWM_Period=1000000;
    Cfg.Timeout=5000000;
    Cfg.Cmd_Time=10000000;
    Cfg.Spd_Max=Cfg.Trq_Rate=FLT_MAX;
    Cfg.Cur_Cmd_Cfg.Trq_Lim=(Struct_Range){-FLT_MAX,FLT_MAX};
    Struct_Drive_Param Wide;
    CHECK(ASW_Param_Build(&Cfg,1,&Wide));
    Struct_Spd_State Spd={.Trq_Ramp=1};
    float Trq;
    CHECK(Trq_Cmd_Step(&Spd,&Wide,(Struct_Range){0,0.1f},0.1f,&Trq) && Trq==0.1f);

    /* 正向更新溢出。旧斜坡可从零经相同转矩入口到达，拒绝时两个写点均保持。 */
    const float Old=0x1.8p+104f;
    float Prepared;
    Spd=(Struct_Spd_State){0};
    CHECK(Trq_Cmd_Step(&Spd,&Wide,Cfg.Cur_Cmd_Cfg.Trq_Lim,Old,&Prepared) && Spd.Trq_Ramp==Old);
    CHECK(!Trq_Cmd_Step(&Spd,&Wide,(Struct_Range){0,FLT_MAX},FLT_MAX,&Trq));
    CHECK(Spd.Trq_Ramp==Old && Trq==0.1f);

    /* 反向极值到正极值，差值先溢出。速度斜坡由独立调用方预置。 */
    Spd=(Struct_Spd_State){.Spd_Ramp=-FLT_MAX};
    CHECK(Trq_Cmd_Step(&Spd,&Wide,Cfg.Cur_Cmd_Cfg.Trq_Lim,-FLT_MAX,&Prepared) && Spd.Trq_Ramp==-FLT_MAX);
    Struct_Drive_In In=Frame;
    In.Drive_Cmd.Trq_Lim=Cfg.Cur_Cmd_Cfg.Trq_Lim;
    In.Drive_Cmd.Target=FLT_MAX;
    CHECK(!Trq_Cmd_Step(&Spd,&Wide,In.Drive_Cmd.Trq_Lim,FLT_MAX,&Trq));
    CHECK(Spd.Trq_Ramp==-FLT_MAX && Trq==0.1f);
    CHECK(!Spd_Ctrl_Step(&Spd,&Wide,&In,(Struct_Range){-1,1},0) && Spd.Spd_Ramp==-FLT_MAX);
    Struct_Cur_Cmd Out={.is_Valid=true};
    const Struct_Motion Motion={.is_Spd_Ready=true};
    CHECK(!Cur_Cmd_Step(&Wide,&In,Motion,&Spd,&Out) && !Out.is_Valid && Spd.Trq_Ramp==-FLT_MAX);
    return 0;
}

/**
 * @brief 核对电机控制各阶段的输入条件与结果。
 *
 * Mtr_Ctrl_Step 的外部相量与旧积分由调用者提供。分阶段检查失败前已经交付的结果。
 */
static int Test_Mtr_Stages(void)
{
    enum { Sensor, Inverse, Modulation, Regulator, Harmonic };
    for (int j=Sensor;j<=Harmonic;++j) {
        Struct_Drive_Cfg Cfg=Product_Cfg_Default();
        Struct_Drive_In In=Frame;
        Struct_Drive_State Unit={.Inst=1,.e_Mode=PE_RUN,.e_Src=PE_TORQUE,.Ctrl={.Cur={.is_Fbk_Pre_Valid=true}}};
        Cfg.is_Decouple=false;
        Cfg.Cur_PI_Volt_Max=FLT_MAX;
        if (j==Sensor) In.Cur_Phs_Meas.X[0]=FLT_MAX;
        /* 两轴相加溢出，或仅一轴使逆变换后有限的相电压越过半最大值。 */
        if (j==Inverse || j==Modulation) Unit.Ctrl.Cur.Integral.X[PE_MD]=0.75f*FLT_MAX;
        if (j==Inverse) Unit.Ctrl.Cur.Integral.X[PE_DD]=0.75f*FLT_MAX;
        if (j==Regulator) {
            Cfg.Kp.X[PE_MD]=FLT_MAX;
            In.Drive_Cmd.e_Src=Unit.e_Src=PE_DIRECT;
            In.Drive_Cmd.is_Direct_Authorized=true;
            In.Drive_Cmd.Direct.Dx=-2;
        }
        if (j==Harmonic) {
            Cfg.Cur_Cmd_Cfg.Harm_Cnt=1;
            Cfg.Cur_Cmd_Cfg.Harm_Omega_Elec_Max=1;
            Cfg.Cur_Cmd_Cfg.Harm[0]=(Struct_Harm){1,4,0};
            In.Drive_Cmd.Target=1.2f;
        }
        Struct_Drive_Param Param;
        CHECK(ASW_Param_Build(&Cfg,1,&Param));
        Struct_Drive_Out Out={.Motion={.is_Spd_Ready=true}};
        Out.Cur_Reg.Integral_Cand.X[0]=5;
        Out.PWM_Mod.Span[0]=7;
        Mtr_Ctrl_Step(&Unit,&Param,&In,false,0,&Out);
        CHECK(Out.Flt==(j==Sensor ? PE_F_SENSOR : j==Harmonic ? 0 : PE_F_CONTROL));
        CHECK(Out.Gate_Req.is_Valid==(j==Harmonic) && Out.is_Cur_Ctrl_Called==(j!=Sensor));
        if (j!=Harmonic) CHECK(Out.PWM_Mod.Span[0]==7 && !Unit.Ctrl.Cur.is_Fbk_Pre_Valid);
        if (j==Regulator) CHECK(Out.Cur_Reg.Integral_Cand.X[0]==5);
        if (j==Inverse || j==Modulation) {
            CHECK(Out.Cur_Reg.Volt_Cmd.X[PE_MD]==0.75f*FLT_MAX);
            CHECK(Out.Cur_Reg.Volt_Cmd.X[PE_DD]==(j==Inverse ? 0.75f*FLT_MAX : 0));
        }
        if (j==Harmonic) CHECK(Out.is_Ctrl_Limited && Out.Cur_Cmd.Point.is_Injection_Removed &&
            !Out.Cur_Cmd.Point.is_Derated && !Out.Cur_Cmd.Point.Cur.X[PE_DD]);
    }
    return 0;
}

/** @brief 依次检查斜坡边界和独立电机控制阶段。 */
int Test_Case_Step(const char *Case_Name)
{
    if (strcmp(Case_Name,"asw_limits")) return 2;
    return Test_Ramp_Limits() || Test_Mtr_Stages();
}
