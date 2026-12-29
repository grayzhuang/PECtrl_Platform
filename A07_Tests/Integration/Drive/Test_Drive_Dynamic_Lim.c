/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file Test_Drive_Dynamic_Lim.c
 * @brief 速度和转矩模式下的动态限矩集成测试。
 *
 * @note 无参 int 检查函数以 0 表示通过，非零表示失败。
 */

#include "Test_Drive_Internal.h"

/**
 * @brief 核对外部限矩与产品限矩交集对给定的约束。
 *
 * @param[in]  RTE     当前实例的调度、参数与控制状态
 * @param[in]  Motion  本拍电角、转速及速度就绪标志
 *
 * @return 检查通过返回 0，断言失败返回非零值。
 */
static int Test_Drive_Cmd_Lim(const Struct_Drive_RTE *RTE, Struct_Motion Motion)
{
    const Struct_Range Unit={-1,1}, Bad={1,2};
    Struct_Drive_In In=Test_Frame(RTE,4);
    const Struct_Drive_Param *Param=Param_Active_Get(RTE);
    Struct_Spd_State Spd={0};
    float Trq=5;
    CHECK(!Spd_Ctrl_Step(NULL,Param,&In,Unit,0) && !Spd_Ctrl_Step(&Spd,NULL,&In,Unit,0));
    CHECK(!Spd_Ctrl_Step(&Spd,Param,NULL,Unit,0) && !Spd_Ctrl_Step(&Spd,Param,&In,Bad,0));
    In.Drive_Cmd.Target=NAN;
    CHECK(!Spd_Ctrl_Step(&Spd,Param,&In,Unit,0) && !Spd.is_Valid);
    In.Drive_Cmd.Target=1;
    CHECK(Spd_Ctrl_Step(&Spd,Param,&In,(Struct_Range){-0.01f,0.01f},0));
    CHECK(Spd.is_Limited && Spd.Trq_Cmd==0.01f && Spd.Spd_Ramp==1);
    CHECK(!Trq_Cmd_Step(NULL,Param,Unit,1,&Trq) && !Trq_Cmd_Step(&Spd,NULL,Unit,1,&Trq));
    CHECK(!Trq_Cmd_Step(&Spd,Param,Unit,1,NULL) && !Trq_Cmd_Step(&Spd,Param,Unit,NAN,&Trq));
    CHECK(Trq==5 && Spd.Trq_Ramp==0);
    Struct_Cur_Cmd Out;
    CHECK(!Cur_Cmd_Step(Param,NULL,Motion,&Spd,&Out) && !Cur_Cmd_Step(Param,&In,Motion,NULL,&Out));
    In.Dc_Bus_Volt_Valid_Mask=0;
    CHECK(Cur_Cmd_Step(Param,&In,Motion,&Spd,&Out) && Out.is_Valid);
    In.Dc_Bus_Volt_Valid_Mask=3;
    for (int j=1;j<10;++j) {
        Struct_Drive_In In_V=In;
        Struct_Spd_State Idle={0};
        if (j==1) In_V.Drive_Cmd.is_Valid=false;
        if (j==2) In_V.Inst=0;
        if (j==3) In_V.Drive_Cmd.Owner=0;
        if (j==4) ++In_V.Ver;
        if (j==5) In_V.Drive_Cmd.Time-=Param->Cfg.Cmd_Time;
        if (j==6) In_V.Drive_Cmd.Trq_Lim=Bad;
        if (j==7) In_V.Drive_Cmd.e_Src=PE_SPEED;
        if (j==8) In_V.Drive_Cmd.e_Src=(Enum_Drive_Cmd_Src)99;
        if (j==9) In_V.Drive_Cmd.Target=NAN;
        CHECK(!Cur_Cmd_Step(Param,&In_V,Motion,&Idle,&Out) && !Out.is_Valid && !Idle.Trq_Ramp);
    }
    Struct_Drive_Cfg Cfg=Product_Cfg_Default();
    Struct_Drive_Param Ramp;
    Cfg.Trq_Rate=1000;
    Spd.Trq_Ramp=-3;
    CHECK(ASW_Param_Build(&Cfg,1,&Ramp) && Trq_Cmd_Step(&Spd,&Ramp,Unit,0,&Trq) && Trq==-1);
    return 0;
}

/**
 * @brief 检查电机控制入口对转矩范围的处理。
 *
 * @param[in]  RTE     当前实例的调度、参数与控制状态
 * @param[in]  Motion  本拍电角、转速及速度就绪标志
 *
 * @return 检查通过返回 0，断言失败返回非零值。
 */
static int Test_Mtr_Lim(const Struct_Drive_RTE *RTE, Struct_Motion Motion)
{
    Struct_Drive_Out Out;
    const Struct_Drive_Param *Param_P=Param_Active_Get(RTE);
    /* 独立整拍尊重调用者的 40 r/min 起点，反馈 20 仅供 PI 计算。 */
    Struct_Drive_State Standalone=RTE->Drive;
    Standalone.Ctrl=(Struct_Mtr_Ctrl_State){.Spd={.Spd_Ramp=40}};
    Struct_Drive_In First=Test_Frame(RTE,4);
    First.Drive_Cmd.e_Src=Standalone.e_Src=PE_SPEED;
    First.Drive_Cmd.Target=80;
    Out=(Struct_Drive_Out){.Motion=Motion};
    Mtr_Ctrl_Step(&Standalone,Param_P,&First,true,20,&Out);
    CHECK(!Out.Flt && Out.is_Spd_Ctrl_Called && Out.Cur_Cmd.is_Valid && Standalone.Ctrl.is_Cur_Cmd_Published);
    CHECK(Standalone.Ctrl.Spd.Spd_Ramp==50 && NEAR(Standalone.Ctrl.Spd.Integral,0.03));
    for (int j=0;j<4;++j) {
        Struct_Drive_State Unit=RTE->Drive;
        Struct_Drive_In In=Test_Frame(RTE,4);
        In.Drive_Cmd.e_Src=Unit.e_Src=PE_SPEED;
        Out=(Struct_Drive_Out){.Motion=Motion};
        if (j==1) In.Drive_Cmd.Trq_Lim=(Struct_Range){1,2};
        if (j==2) {
            Struct_Drive_In Pre=Test_Frame(RTE,3);
            Pre.Drive_Cmd.e_Src=PE_SPEED;
            CHECK(Spd_Ctrl_Step(&Unit.Ctrl.Spd,Param_P,&Pre,Pre.Drive_Cmd.Trq_Lim,0));
            Unit.Ctrl.is_Cur_Cmd_Published=false;
        }
        if (j==3) In.Trip_Bridge_Mask=1;
        Mtr_Ctrl_Step(&Unit,Param_P,&In,j!=2,0,&Out);
        CHECK(Out.Flt==(j==3 ? PE_F_TRIP : 0));
        CHECK(Out.Gate_Req.is_Valid==!(j%2) && Out.is_Spd_Ctrl_Called==(j!=2));
        if (j==2) CHECK(!Out.is_Waiting && Out.Cur_Cmd.Origin==3 && Unit.Ctrl.Spd.Evt==3);
    }
    for (int j=0;j<2;++j) {
        Struct_Drive_State Unit=RTE->Drive;
        Struct_Drive_In In=Test_Frame(RTE,4);
        /* 用本拍故障或尚未到期的首个速度拍阻止发布。 */
        Unit.Ctrl.is_Cur_Cmd_Published=false;
        if (j) {
            Unit.e_Src=In.Drive_Cmd.e_Src=PE_SPEED;
            Unit.Ctrl.Spd=(Struct_Spd_State){0};
        } else In.Dc_Bus_Volt_Valid_Mask=1;
        Out=(Struct_Drive_Out){.Motion=Motion};
        Mtr_Ctrl_Step(&Unit,Param_P,&In,false,0,&Out);
        CHECK(Out.Flt==(j ? 0 : PE_F_BUS) && Out.is_Waiting==(j!=0));
        CHECK(!Out.Cur_Cmd.is_Valid && !Unit.Ctrl.is_Cur_Cmd_Published && !Out.Gate_Req.is_Permit);
    }
    return 0;
}

/** @brief 从同一启动快照分支，对照限矩收紧、错误载荷退运和斜坡已更新后给定失败的状态。 */
int Test_Dynamic_Lim(void)
{
    Struct_Drive_RTE RTE;
    Struct_Drive_Out Out;
    CHECK(!Test_Startup(&RTE,&Out,1));
    /* 同一启动快照只读复用，单元各自准备可写状态。 */
    CHECK(!Test_Drive_Cmd_Lim(&RTE,Out.Motion));
    CHECK(!Test_Mtr_Lim(&RTE,Out.Motion));
    for (int i=0; i<8; ++i) {
        Struct_Drive_RTE RTE_B = RTE;
        Struct_Drive_In In = Test_Frame(&RTE_B,4);
        In.Drive_Cmd.Trq_Lim = (Struct_Range){-0.3f,0.6f};
        if (i==1) In.Drive_Cmd.Target=-1.2f;
        if (i==2) In.Drive_Cmd.Trq_Lim=(Struct_Range){0,0};
        if (i==3) In.Drive_Cmd.Trq_Lim.Low=NAN;
        if (i==4) In.Drive_Cmd.Trq_Lim.High=INFINITY;
        if (i==5) In.Drive_Cmd.Target=NAN;
        if (i==6) In.Drive_Cmd.Trq_Lim=(Struct_Range){1,-1};
        if (i==7) In.Dc_Bus_Volt_Meas[1]=Param_Active_Get(&RTE_B)->Cfg.Common_Flt.Dc_Bus_Under_Volt;
        CHECK(Test_Step(&RTE_B,In,&Out)==PE_OK);
        if (i<3) {
            CHECK(!Out.Flt && Out.Cur_Cmd.is_Valid && Out.Cur_Cmd.Point.is_Derated && Out.is_Ctrl_Limited);
            CHECK(NEAR(Out.Cur_Cmd.Point.Trq_Est,i==0 ? 0.6 : i==1 ? -0.3 : 0));
        } else {
            CHECK(Out.Flt==(i==7 ? PE_F_UNDER : 0));
            if (i<7) CHECK(Out.e_Mode==PE_STANDBY && !RTE_B.Drive.Flt_Latched && !RTE_B.Drive.First_Cause);
            CHECK(!Out.Gate_Req.is_Valid && RTE_B.PWM.is_Inhibit_Cmd);
        }
    }
    /* 同一已绑定参数组。切换电压和原电压边界两侧的转速均不改变基波指令。 */
    Struct_Drive_Param Param=(*Param_Active_Get(&RTE));
    Struct_Motion Motion={.is_Spd_Ready=true};
    Struct_Spd_State Src={0};
    Struct_Cur_Cmd Given={0};
    for (int j=0;j<3;++j) {
        Struct_Drive_In In_V=Test_Frame(&RTE,4);
        if (j) In_V.Dc_Bus_Volt_Meas[j-1]=30;
        Motion.Omega_Elec=j==0 ? 438.25f : j==1 ? 438.34738f : 500;
        CHECK(Cur_Cmd_Step(&Param,&In_V,Motion,&Src,&Given));
        CHECK(Given.is_Valid && Given.Point.Cur.X[PE_MD]==0 && NEAR(Given.Point.Cur.X[PE_MQ],2));
        CHECK(NEAR(Given.Point.Trq_Est,1.2) && !Given.Point.is_Derated);
    }
    Motion.Omega_Elec=0;
    /* 错误载荷在运行中触发退运。恢复目标本身不能代替新使能沿。 */
    Struct_Drive_RTE Restart=RTE;
    for (uint32_t k=4;k<=9;++k) {
        Struct_Drive_In In=Test_Frame(&Restart,k);
        if (k==5) In.Drive_Cmd.Target=NAN;
        if (k==7) In.Drive_Cmd.is_Enb=false;
        CHECK(Test_Step(&Restart,In,&Out)==PE_OK && !Out.Flt && !Restart.Drive.Flt_Latched);
        CHECK(Out.e_Mode==((k==4 || k>=8) ? PE_RUN : PE_STANDBY));
        CHECK(Out.Gate_Req.is_Permit==(k==4 || k==9) && Restart.PWM.is_Inhibit_Cmd==!Out.Gate_Req.is_Permit);
        if (k==5) CHECK(!Restart.Drive.Ctrl.is_Cur_Cmd_Published && !Restart.Drive.Ctrl.Cur.is_Fbk_Pre_Valid);
    }
    /* 独立给定在斜坡更新后拒绝坏运动量，电机单元收尾清状态。 */
    Struct_Drive_Cfg Ramp_Cfg=Product_Cfg_Default();
    Ramp_Cfg.Trq_Rate=10000;
    Struct_Drive_Param Ramp;
    CHECK(ASW_Param_Build(&Ramp_Cfg,Param_Active_Get(&RTE)->Ver,&Ramp));
    Struct_Drive_In Req=Test_Frame(&RTE,4);
    Struct_Drive_State Running=RTE.Drive;
    Running.Ctrl.Spd.Trq_Ramp=0;
    Running.Ctrl.is_Cur_Cmd_Published=false;
    Struct_Drive_Out Ready={.Motion=Motion};
    Mtr_Ctrl_Step(&Running,&Ramp,&Req,false,0,&Ready);
    CHECK(Ready.Cur_Cmd.is_Valid && Running.Ctrl.is_Cur_Cmd_Published && Running.Ctrl.Spd.Trq_Ramp==1);
    CHECK(Running.Ctrl.Cur.is_Fbk_Pre_Valid && Running.Ctrl.Cur.Integral.X[PE_MQ]!=0);
    Req.Drive_Cmd.Target=2;
    Struct_Drive_In Next=Req;
    ++Next.Evt;
    Next.Now+=100;
    /* 复用同一非零前态，分别检查关断、角速度非法和角度越界。 */
    for (int j=0;j<3;++j) {
        Struct_Drive_State Unit=Running;
        Struct_Motion Bad=Motion;
        if (j==0) Unit.e_Mode=PE_STANDBY;
        if (j==1) Bad.Omega_Elec=NAN;
        if (j==2) Bad.Theta_Elec=nextafterf(128*PE_TAU_F,INFINITY);
        Struct_Drive_Out Out_Y={.Motion=Bad};
        Mtr_Ctrl_Step(&Unit,&Ramp,&Next,false,0,&Out_Y);
        CHECK(!Out_Y.Flt && !Out_Y.Gate_Req.is_Permit && !Out_Y.is_Cur_Ctrl_Called && !Out_Y.Cur_Cmd.is_Valid);
        CHECK(!Unit.Ctrl.is_Cur_Cmd_Published && !Unit.Ctrl.Spd.Trq_Ramp && !Unit.Ctrl.Cur.is_Fbk_Pre_Valid);
        CHECK(!Unit.Ctrl.Cur.Integral.X[PE_MQ]);
        if (!j) continue;
        Struct_Spd_State Spd_Sp={0};
        CHECK(!Cur_Cmd_Step(&Ramp,&Req,Bad,&Spd_Sp,&Given) && !Given.is_Valid);
        CHECK(Spd_Sp.Trq_Ramp==1);
        CHECK(Cur_Cmd_Step(&Ramp,&Next,Motion,&Spd_Sp,&Given) && Spd_Sp.Trq_Ramp==2);
        /* 独立速度拍仍接收外部旧速度和目标。已配置限幅不能掩盖无穷输入。 */
        Unit=RTE.Drive;
        Struct_Drive_In In_V=Next;
        Unit.e_Src=In_V.Drive_Cmd.e_Src=PE_SPEED;
        if (j==2) In_V.Drive_Cmd.Target=INFINITY;
        Out_Y=(Struct_Drive_Out){.Motion=Motion};
        Mtr_Ctrl_Step(&Unit,&Ramp,&In_V,true,j==2 ? 0 : INFINITY,&Out_Y);
        CHECK(Out_Y.is_Spd_Ctrl_Called && !Out_Y.Flt && !Out_Y.Cur_Cmd.is_Valid && !Unit.Ctrl.Spd.is_Valid);
        Spd_Sp=(Struct_Spd_State){0};
        Bad.is_Spd_Ready=false;
        CHECK(!Cur_Cmd_Step(&Ramp,&Next,Bad,&Spd_Sp,&Given) && Spd_Sp.Trq_Ramp==0);
    }
    /* 直给使用已就绪的运动量，与上面两种坏运动量无关。 */
    Struct_Drive_In Direct=Next;
    Direct.Drive_Cmd.e_Src=PE_DIRECT;
    Struct_Spd_State Idle={0};
    CHECK(!Cur_Cmd_Step(&Ramp,&Direct,Motion,&Idle,&Given) && !Given.is_Valid && Idle.Trq_Ramp==0);
    Direct.Drive_Cmd.is_Direct_Authorized=true;
    Direct.Drive_Cmd.Target=NAN;
    Direct.Drive_Cmd.Direct=(Struct_Dq){0,3.1f};
    CHECK(Cur_Cmd_Step(&Ramp,&Direct,Motion,&Idle,&Given) && Given.is_Valid && Given.Point.is_Derated);
    CHECK(Given.Point.Cur.X[PE_MQ]==3 && Idle.Trq_Ramp==0);
    const Struct_Dq Bad_Direct[]={{NAN,1},{0,NAN},{INFINITY,1},{0,-INFINITY}};
    for (int j=0;j<4;++j) {
        Direct.Drive_Cmd.Direct=Bad_Direct[j];
        CHECK(!Cur_Cmd_Step(&Ramp,&Direct,Motion,&Idle,&Given) && !Given.is_Valid && !Given.Evt && !Given.Point.Trq_Est);
    }
    /* 独立单元校验外来保持时效。整拍内部按分频保持，仅实际命令受通信时限约束。 */
    for (int j=0;j<3;++j) {
        Struct_Drive_In In_V=Test_Frame(&RTE,4);
        In_V.Drive_Cmd.e_Src=PE_SPEED;
        Src=(Struct_Spd_State){.is_Valid=true,.Evt=2,.Time=In_V.Now-(Param.Cfg.Cmd_Time-1U+(uint32_t)j)};
        CHECK(Cur_Cmd_Step(&Param,&In_V,Motion,&Src,&Given)==(j==0));
        if (!j) CHECK(Given.Origin==2 && Given.Evt==4);
        else CHECK(!Given.is_Valid);
        Struct_Drive_RTE Held=RTE;
        Held.Drive.e_Src=PE_SPEED;
        Held.Drive.Ctrl.Spd=Src;
        CHECK(Test_Step(&Held,In_V,&Out)==PE_OK && !Out.is_Spd_Ctrl_Called);
        CHECK(!Out.Flt && Out.Cur_Cmd.is_Valid && Out.Cur_Cmd.Origin==2 && Out.Gate_Req.is_Permit);
        Held=RTE;
        In_V=Test_Frame(&Held,4);
        In_V.Drive_Cmd.Time=In_V.Now-(Param.Cfg.Cmd_Time-1U+(uint32_t)j);
        CHECK(Test_Step(&Held,In_V,&Out)==PE_OK && Out.Flt==(j ? PE_F_LINK : 0));
    }
    Struct_Spd_State Spd = {.Integral=0.5f};
    Struct_Drive_In In = Test_Frame(&RTE,4);
    CHECK(Spd_Ctrl_Step(&Spd,Param_Active_Get(&RTE),&In,(Struct_Range){0,0},0));
    CHECK(Spd.Trq_Cmd==0 && Spd.is_Limited && Spd.Integral==0.5f);
    return 0;
}
