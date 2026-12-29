/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file Test_Drive_Elec.c
 * @brief 反馈质量、相电流保护与电流积分提交测试。
 *
 * @note 无参 int 检查函数以 0 表示通过，非零表示失败。
 */

#include "Test_Drive_Internal.h"
#include <float.h>
#if PE_UNIT_TEST
#include "Drive_Ctrl_Internal.h"

/**
 * @brief 验证反馈健康条件和异常恢复资格。
 *
 * 独立实例区分当拍故障与恢复资格，绝不在正式整拍前重复消费同一实例。
 */
static int Test_Fbk_Health(void)
{
    Struct_Drive_RTE RTE;
    const Struct_Drive_Cfg Cfg=Product_Cfg_Default();
    CHECK(Drive_RTE_Init(&RTE,&Cfg,1,0,1)==PE_OK);
    RTE.Drive.e_Mode=PE_STANDBY;
    Struct_Drive_Out Out={0};
    for (uint32_t k=0;k<3;++k) {
        Struct_Drive_In In=Test_Frame(&RTE,k);
        CHECK(UT_Drive_Ctrl_Fbk_Step(&RTE.Drive,Param_Active_Get(&RTE),&In,&Out)==(k==2));
        CHECK(!Out.Flt);
    }
    for (int j=0;j<4;++j) {
        Struct_Drive_State State=RTE.Drive;
        Struct_Drive_In In=Test_Frame(&RTE,3);
        if (j==0) In.Cur_Phs_Valid_Mask=55;
        if (j==1) In.Dc_Bus_Volt_Valid_Mask=1;
        if (j==2) In.Cur_Phs_Meas.X[2]=Cfg.Sustained;
        if (j==3) {
            State.e_Mode=PE_ADC_CALIB;
            In.is_Offs_OK=false;
        }
        CHECK(!UT_Drive_Ctrl_Fbk_Step(&State,Param_Active_Get(&RTE),&In,&Out));
        CHECK(Out.Flt==(j==0 ? PE_F_SENSOR : j==1 ? PE_F_BUS : 0));
        CHECK(!State.Flt_Latched);
    }
    return 0;
}
#endif

/**
 * @brief 核对分相测量异常与保护证据。
 *
 * C、U 同时达到持续过流阈值，两桥时间不同，确认边沿相差一拍。
 */
static int Test_Phs_Evidence(void)
{
    Struct_Drive_RTE RTE;
    const Struct_Drive_Cfg Cfg = Product_Cfg_Default();
    CHECK(Drive_RTE_Init(&RTE,&Cfg,1,0,1)==PE_OK);
    Struct_Drive_Out Out = {0};
    Struct_Drive_In In = Test_Frame(&RTE,0);
    In.is_Offs_OK = false;
    In.Cur_Phs_Valid_Mask = 55;
    In.Cur_Phs_Meas.X[2] = Cfg.Instant;
    CHECK(Drive_Ctrl_Step(&RTE.Drive,Param_Active_Get(&RTE),&In,false,&Out)==PE_OK && Out.Flt==PE_F_SENSOR);
    CHECK(RTE.Drive.Flt_Latched==PE_F_SENSOR && !Out.Gate_Req.is_Permit);
    CHECK(RTE.Drive.Bad_Phs_Mask==8 && !RTE.Drive.Over_Phs_Mask);
    for (int i=0; i<6; ++i) CHECK(RTE.Drive.Cur_Phs_Flt[i].e_Timer==PE_TIMER_IDLE);

    CHECK(Drive_RTE_Init(&RTE,&Cfg,1,0,1)==PE_OK);
    RTE.Drive.e_Mode = PE_STANDBY;
    for (uint32_t k=1; k<=4; ++k) {
        In = Test_Frame(&RTE,k);
        In.Drive_Cmd.is_Enb = false;
        In.Time.Sample_Time[0] = 100*k - 20;
        In.Time.Sample_Time[1] = 100*k - (k==3 ? 11 : 10);
        In.Cur_Phs_Meas.X[2] = Cfg.Sustained;
        In.Cur_Phs_Meas.X[3] = -Cfg.Sustained;
        CHECK(Drive_Ctrl_Step(&RTE.Drive,Param_Active_Get(&RTE),&In,false,&Out)==PE_OK);
        CHECK(!RTE.Drive.Cur_Phs_Flt[2].is_Release_OK && !RTE.Drive.Cur_Phs_Flt[3].is_Release_OK);
        if (k==1) {
            for (int i=0; i<6; ++i) {
                CHECK(RTE.Drive.Cur_Phs_Flt[i].Start == (i<3 ? 80U : 90U));
                CHECK(RTE.Drive.Cur_Phs_Flt[i].e_Timer == (i==2 || i==3 ? PE_TIMER_ON : PE_TIMER_OFF));
            }
        }
        CHECK(Out.Flt == (k<3 ? 0 : PE_F_PHASE));
        CHECK(RTE.Drive.Over_Phs_Mask == (k<3 ? 0 : k==3 ? 4 : 12));
    }
    for (int i=0;i<6;++i) {
        const uint16_t Bit=(uint16_t)(1U<<i);
        const float Values[] = {nextafterf(Cfg.Release,0),Cfg.Release,nextafterf(Cfg.Sustained,0),
                                Cfg.Sustained,nextafterf(Cfg.Instant,0),Cfg.Instant};
        for (int N=0;N<6;++N) {
            Struct_Drive_State State;
            CHECK(Drive_Ctrl_Init(&State,1,Param_Active_Get(&RTE))==PE_OK);
            State.e_Mode=PE_STANDBY;
            for (uint32_t k=0;k<3;++k) {
                In=Test_Frame(&RTE,k);
                In.Cur_Phs_Meas.X[i]=Values[N];
                CHECK(Drive_Ctrl_Step(&State,Param_Active_Get(&RTE),&In,false,&Out)==PE_OK);
                const bool is_Trip=N==5 || (N>=3 && k==2);
                CHECK(State.Over_Phs_Mask==(is_Trip ? Bit : 0) && State.Cur_Phs_Flt[i].is_Confirm==is_Trip);
                CHECK(State.Cur_Phs_Flt[i].is_Release_OK==(N==0 && k==2));
            }
        }
        Struct_Drive_State Missing;
        CHECK(Drive_Ctrl_Init(&Missing,1,Param_Active_Get(&RTE))==PE_OK);
        In=Test_Frame(&RTE,0);
        In.Cur_Phs_Valid_Mask^=Bit;
        CHECK(Drive_Ctrl_Step(&Missing,Param_Active_Get(&RTE),&In,false,&Out)==PE_OK && Out.Flt==PE_F_SENSOR);
        CHECK(Missing.Bad_Phs_Mask==Bit && !Missing.Cur_Phs_Flt[i].is_Release_OK);
    }
    /* 环绕计时后稳定健康，再经历回差、失效、瞬时动作和恢复。 */
    Struct_Flt_Confirm Ref[10]={0};
    Struct_Drive_State State;
    CHECK(Drive_Ctrl_Init(&State,1,Param_Active_Get(&RTE))==PE_OK);
    State.e_Mode=PE_STANDBY;
    for (uint32_t k=0; k<30; ++k) {
        In=Test_Frame(&RTE,k);
        In.Time.Sample_Time[0]=In.Time.Sample_Time[1]=k*100U-150U;
        if (k==6) In.Cur_Phs_Valid_Mask=62;
        if (k==7) In.Dc_Bus_Volt_Valid_Mask=1;
        if (k==8) In.Cur_Phs_Meas.X[1]=Cfg.Release;
        if (k==9) In.Cur_Phs_Meas.X[2]=Cfg.Instant;
        if (k>=10 && k<13) In.Cur_Phs_Meas.X[3]=-Cfg.Sustained;
        if (k==13) In.Dc_Bus_Volt_Meas[0]=25;
        if (k==14) In.Dc_Bus_Volt_Meas[1]=60;
        CHECK(Drive_Ctrl_Step(&State,Param_Active_Get(&RTE),&In,false,&Out)==PE_OK);
        for (int i=0;i<10;++i) {
            const bool is_Phs=i<6;
            const int j=is_Phs ? i/3 : (i-6)/2;
            const bool is_Valid=is_Phs ? (In.Cur_Phs_Valid_Mask & (1U<<i)) : (In.Dc_Bus_Volt_Valid_Mask & (1U<<j));
            const float X=is_Phs ? fabsf(In.Cur_Phs_Meas.X[i]) : In.Dc_Bus_Volt_Meas[j];
            const bool is_Trip=is_Phs ? X>=Cfg.Sustained : (i%2 ? X>=60 : X<=25);
            Struct_Flt_Evidence In_E={.e_Kind=is_Valid ? PE_NEW : PE_BREAK,.Tick=In.Time.Sample_Time[j],
                .is_Trip=is_Valid && is_Trip,.is_Healthy=is_Valid && (is_Phs ? X<Cfg.Release : !is_Trip),
                .is_Detect=true,.is_Recover=true,.is_Force_Trip=is_Valid && is_Phs && X>=Cfg.Instant};
            CHECK(Flt_Confirm_Step(&Ref[i],In_E,is_Phs ? Cfg.On_Time : 0,is_Phs ? Cfg.Off_Time : 0)==is_Valid);
            const Struct_Flt_Confirm *Actual=is_Phs ? &State.Cur_Phs_Flt[i] :
                (i%2 ? &State.Bus[j].Over : &State.Bus[j].Under);
            CHECK(Actual->e_Timer==Ref[i].e_Timer && Actual->Start==Ref[i].Start);
            CHECK(Actual->is_Confirm==Ref[i].is_Confirm && Actual->is_Release_OK==Ref[i].is_Release_OK);
        }
    }
    return 0;
}

/**
 * @brief 核对积分候选在提交、保持和清零路径下的终值。
 *
 * 拍初、候选与清零值互异。四个桥掩码逐一判定提交或保持。
 * 每次调用前已清空输出，只检查本次是否生成请求，旧请求的清理由上游负责。
 */
static int Test_Commit_Paths(void)
{
    const Struct_Drive_In In={.Time={.Load_ID=41,.Clk=7}};
    const Struct_Axes Old={{1,2,3,4}}, Next={{-1,-2,-3,-4}};
    for (int k=0;k<7;++k) {
        Struct_Cur_Ctrl_State State={.is_Fbk_Pre_Valid=true,.Integral=Old};
        Struct_Drive_Out Out={0};
        Out.is_Cur_Ctrl_Called=k<4;
        Out.PWM_Mod.Span_Lim_Mask=k<4 ? (uint16_t)k : 0;
        Out.PWM_Mod.Duty=(Struct_Phs){{0.2f,0.3f,0.4f,0.5f,0.6f,0.7f}};
        Out.Cur_Reg.Integral_Cand=Next;
        if (k==5) Out.Flt=PE_F_TRIP;
        Cur_Ctrl_Commit(&State,&In,k==6 ? PE_GATE_OFF : PE_GATE_PWM,false,&Out);
        CHECK(State.is_Fbk_Pre_Valid==(k<5) && Out.Gate_Req.is_Valid==(k<4) && Out.Gate_Req.is_Permit==(k<4));
        CHECK(Out.is_Ctrl_Limited==(k>0 && k<4));
        for (int j=0;j<4;++j)
            CHECK(State.Integral.X[j]==(k==0 ? Next.X[j] : k<4 ? Old.X[j] : 0));
        if (k<4) {
            CHECK(Out.Gate_Req.e_Gate==PE_GATE_PWM && Out.Gate_Req.Load_ID==41 && Out.Gate_Req.Clk==7);
            for (int j=0;j<6;++j) CHECK(Out.Gate_Req.Duty.X[j]==Out.PWM_Mod.Duty.X[j]);
        }
    }
    return 0;
}

/** @brief 对比独立入口和整拍的给定与六相请求，再让单桥连续饱和以检查四轴积分保持。 */
int Test_Elec(void)
{
    CHECK(!Test_Commit_Paths());
    CHECK(!Test_Phs_Evidence());
#if PE_UNIT_TEST
    CHECK(!Test_Fbk_Health());
#endif
    Struct_Drive_RTE RTE;
    Struct_Drive_Out Out;
    CHECK(!Test_Startup(&RTE,&Out,1));
    float Value;
    CHECK(ADC_Convert(2000,(Struct_ADC){4095,2048,-0.125f},&Value) && Value==6);
    CHECK(!ADC_Convert(4096,(Struct_ADC){4095,2048,1},&Value));
    Struct_Drive_RTE Missing = RTE;
    Struct_Drive_In In = Test_Frame(&Missing,4);
    Struct_Window_State Window = PC_Window_Build(&In);
    Window.PWM_Available_Mask = 31;
    CHECK(Drive_RTE_Step(&Missing,&In,&Window,&Out)==PE_OK && Out.Gate_Req.is_Valid && Missing.PWM.is_Inhibit_Cmd);
    CHECK(!Out.Flt && !Missing.Drive.Flt_Latched && !Missing.Drive.First_Cause);
    CHECK(!memcmp(RTE.PWM.Cmp,Missing.PWM.Cmp,sizeof RTE.PWM.Cmp));
    CHECK(Test_Step(&Missing,Test_Frame(&Missing,5),&Out)==PE_OK &&
          Out.Gate_Req.is_Valid && !Missing.PWM.is_Inhibit_Cmd);
    Struct_Drive_RTE RTE_A;
    /* 在真实发布点对照独立电机和整拍的给定与六相请求。 */
    Struct_Drive_In Good = Test_Frame(&RTE,4);
    Struct_Drive_Out Generated = {0};
    Generated.Motion.is_Spd_Ready=true;
    Struct_Drive_State Unit=RTE.Drive;
    Mtr_Ctrl_Step(&Unit,Param_Active_Get(&RTE),&Good,false,0,&Generated);
    CHECK(Generated.is_Cur_Ctrl_Called && Generated.Gate_Req.is_Valid && Generated.Cur_Cmd.is_Valid && !Generated.Flt);
    Struct_Drive_RTE Normal=RTE;
    CHECK(Test_Step(&Normal,Good,&Out)==PE_OK && !Out.Flt && Out.is_Cur_Ctrl_Called && Out.Gate_Req.is_Permit);
    CHECK(Out.Cur_Cmd.is_Valid && Out.Cur_Cmd.Inst==Good.Inst && Out.Cur_Cmd.Evt==Good.Evt);
    CHECK(Out.Cur_Cmd.Ver==Good.Ver && Good.Ver==Param_Active_Get(&RTE)->Ver);
    CHECK(Generated.Cur_Cmd.Inst==Good.Inst && Generated.Cur_Cmd.Ver==Good.Ver);
    CHECK(Generated.Cur_Cmd.Evt==Good.Evt && Generated.Gate_Req.is_Permit && Out.Gate_Req.is_Valid);
    for (int j=0;j<PE_AXES;++j) {
        CHECK(isfinite(Out.Cur_Cmd.Point.Cur.X[j]));
        CHECK(Out.Cur_Cmd.Point.Cur.X[j]==Generated.Cur_Cmd.Point.Cur.X[j]);
    }
    CHECK(!memcmp(&Generated.Gate_Req.Duty,&Out.Gate_Req.Duty,sizeof Out.Gate_Req.Duty));
    CHECK(Test_Step(&Normal,Good,&Out)==PE_DUPLICATE && !Out.is_Cur_Ctrl_Called && !Out.Gate_Req.is_Valid);
    CHECK(Normal.Calls==RTE.Calls+1 && !Normal.PWM.is_Inhibit_Cmd);
    CHECK(NEAR(Normal.Drive.Ctrl.Cur.Integral.X[1],0.2));
    /* 只在外部帧注入错误。命令链路失效与载荷错误分别归因。 */
    for (int j=0;j<4;++j) {
        Struct_Drive_RTE Bad=RTE;
        Struct_Drive_In In_V=Good;
        if (j==0) ++In_V.Inst;
        if (j==1) ++In_V.Ver;
        if (j==2) In_V.Drive_Cmd.is_Valid=false;
        if (j==3) In_V.Drive_Cmd.Target=NAN;
        CHECK(Test_Step(&Bad,In_V,&Out)==PE_OK);
        if (j==3) CHECK(Out.e_Mode==PE_STANDBY && !Bad.Drive.Flt_Latched);
        CHECK(Out.Flt==(j<2 ? PE_F_FRAME : j==2 ? PE_F_LINK : 0) && Bad.Drive.First_Cause==Out.Flt);
        CHECK(!Out.Cur_Cmd.is_Valid && !Out.is_Cur_Ctrl_Called && !Out.Gate_Req.is_Valid && !Out.Gate_Req.is_Permit);
        CHECK(!Bad.Drive.Ctrl.Cur.is_Fbk_Pre_Valid && Bad.PWM.is_Inhibit_Cmd);
    }
    for (int j=0;j<4;++j) {
        Struct_Drive_State State=RTE.Drive;
        Struct_Drive_In In_V=Good;
        State.ADC_Ver=1;
        In_V.ADC=(Struct_ADC_Quality){.Inst=In_V.Inst,.Ver=1,.Evt=In_V.Evt,
            .Sample=In_V.Sample,.Time=In_V.Time.Sample_Time[0],.Received_Mask=255,.is_Offs_Ready=true};
        if (!j) In_V.Cur_Phs_Valid_Mask=0x13f;
        else {
            In_V.Dc_Bus_Volt_Valid_Mask=7;
            In_V.ADC.Bus_Failed_Mask=4;
            if (j==2) In_V.Drive_Cmd.is_Enb=false;
            if (j==3) In_V.Trip_Bridge_Mask=1;
        }
        const uint32_t Expected[]={PE_F_SENSOR,PE_F_BUS,PE_F_BUS,PE_F_BUS|PE_F_TRIP};
        CHECK(Drive_Ctrl_Step(&State,Param_Active_Get(&RTE),&In_V,false,&Out)==PE_OK);
        CHECK(Out.Flt==Expected[j] && State.First_Cause==Expected[j]);
        CHECK(!Out.is_Cur_Ctrl_Called && !Out.Gate_Req.is_Valid);
    }
    /* 单独换算不消费母线，整拍电机仍须拒绝错误掩码。另测未就绪运动量。 */
    Unit=RTE.Drive;
    Good.Dc_Bus_Volt_Valid_Mask=7;
    Struct_Spd_State Independent=Unit.Ctrl.Spd;
    CHECK(Cur_Cmd_Step(Param_Active_Get(&RTE),&Good,Generated.Motion,&Independent,&Generated.Cur_Cmd));
    CHECK(!Generated.Flt && Generated.Cur_Cmd.is_Valid && Generated.Cur_Cmd.Evt==Good.Evt);
    Mtr_Ctrl_Step(&Unit,Param_Active_Get(&RTE),&Good,false,0,&Generated);
    CHECK(Generated.Flt==PE_F_BUS && !Generated.Gate_Req.is_Valid && !Generated.Cur_Cmd.is_Valid);
    Good=Test_Frame(&RTE,4);
    Unit=RTE.Drive;
    Unit.Motion=(Struct_Motion_State){0};
    CHECK(Drive_Ctrl_Step(&Unit,Param_Active_Get(&RTE),&Good,false,&Out)==PE_OK && !Out.Flt);
    CHECK(Out.e_Mode==PE_RUN && !Out.Cur_Cmd.is_Valid && !Out.Gate_Req.is_Permit && !Unit.Ctrl.Cur.is_Fbk_Pre_Valid);
    Unit=RTE.Drive;
    Unit.Motion=(Struct_Motion_State){0};
    Unit.Ctrl.is_Cur_Cmd_Published=false;
    Unit.e_Src=Good.Drive_Cmd.e_Src=PE_SPEED;
    CHECK(Drive_Ctrl_Step(&Unit,Param_Active_Get(&RTE),&Good,false,&Out)==PE_OK && !Out.Flt && Out.is_Waiting);
    CHECK(!Out.Gate_Req.is_Valid && !Unit.Ctrl.Cur.is_Fbk_Pre_Valid);
    Struct_Drive_Cfg Cfg = Product_Cfg_Default();
    Cfg.Kp.X[1] = NAN;
    CHECK(Drive_RTE_Init(&RTE_A,&Cfg,1,0,1)==PE_INVALID && (RTE_A.Drive.Flt_Latched&PE_F_CONFIG));
    /* 合法有限增益与 2 A 误差的乘积溢出。 */
    Cfg.Kp.X[1] = FLT_MAX;
    CHECK(Drive_RTE_Init(&RTE_A,&Cfg,1,0,1)==PE_OK);
    for (uint32_t k=0;k<4;++k) CHECK(Test_Step(&RTE_A,Test_Frame(&RTE_A,k),&Out)==PE_OK && !Out.Flt);
    CHECK(Test_Step(&RTE_A,Test_Frame(&RTE_A,4),&Out)==PE_OK && Out.Flt==PE_F_CONTROL && !Out.Gate_Req.is_Valid);
    CHECK(Out.is_Cur_Ctrl_Called && Out.e_Mode==PE_FAILURE && RTE_A.Drive.e_Mode==PE_FAILURE);
    CHECK(!RTE_A.Drive.Ctrl.is_Cur_Cmd_Published && !RTE_A.Drive.Ctrl.Cur.is_Fbk_Pre_Valid &&
          !Out.Cur_Cmd.is_Valid && !RTE_A.Drive.Drive_Cmd_Edge.is_Low_Rst);
    for (int i=0;i<4;++i) CHECK(RTE_A.Drive.Ctrl.Cur.Integral.X[i]==0);
    /* 受限桥收窄到 20% 占空跨度。小给定先建立积分，再连续两拍饱和。 */
    for (unsigned Mask=1; Mask<=3; ++Mask) {
        Cfg=Product_Cfg_Default();
        Cfg.Kp.X[1]=4;
        for (int j=0;j<2;++j)
            if (Mask&(1U<<j)) Cfg.Bridge[j].Duty=(Struct_Range){0.4f,0.6f};
        CHECK(Drive_RTE_Init(&RTE_A,&Cfg,1,0,1)==PE_OK);
        for (uint32_t k=0;k<=4;++k) {
            Struct_Drive_In In_V=Test_Frame(&RTE_A,k);
            In_V.Drive_Cmd.Target=0.3f;
            if (k==4) {
                In_V.Cur_Phs_Meas.X[0]=0.12f;
                In_V.Cur_Phs_Meas.X[1]=-0.02f;
                In_V.Cur_Phs_Meas.X[2]=-0.10f;
            }
            CHECK(Test_Step(&RTE_A,In_V,&Out)==PE_OK && !Out.Flt && !Out.PWM_Mod.Span_Lim_Mask);
        }
        Struct_Axes Old=RTE_A.Drive.Ctrl.Cur.Integral;
        for (int j=0;j<4;++j) CHECK(Old.X[j]!=0);
        Struct_Param_Calib Req={.Inst=1,.ID=1,.Base=1,.is_Authorized=true,.e_Action=PE_PI_TUNE,
                                .Field_Mask=0x20,.Ki={{0,900}}};
        CHECK(Param_Calib_Step(&RTE_A,Req)==PE_READY);
        for (uint32_t k=5;k<=6;++k) {
            CHECK(Test_Step(&RTE_A,Test_Frame(&RTE_A,k),&Out)==PE_OK && !Out.Flt && Out.is_Cur_Ctrl_Called);
            CHECK(Out.Gate_Req.is_Valid && Out.is_Ctrl_Limited && Out.PWM_Mod.Span_Lim_Mask==Mask);
            CHECK(!memcmp(&Old,&RTE_A.Drive.Ctrl.Cur.Integral,sizeof Old));
            CHECK(RTE_A.Param_Calib.Reason==PE_TUNE_WAIT_LIMIT && Param_Active_Get(&RTE_A)->Ver==1);
            CHECK(NEAR(Out.Cur_Reg.Integral_Cand.X[1],Old.X[1]+0.2));
            for (int j=0;j<2;++j) CHECK((Out.PWM_Mod.Scale[j]<1)==!!(Mask&(1U<<j)));
        }
        Struct_Drive_In In_V=Test_Frame(&RTE_A,7);
        In_V.Drive_Cmd.Target=0.3f;
        CHECK(Test_Step(&RTE_A,In_V,&Out)==PE_OK && !Out.Flt && Out.Gate_Req.is_Valid && !Out.PWM_Mod.Span_Lim_Mask);
        CHECK(NEAR(RTE_A.Drive.Ctrl.Cur.Integral.X[1],Old.X[1]+0.05));
        CHECK(RTE_A.Param_Calib.Applied_Evt==7 && Param_Active_Get(&RTE_A)->Ver==2);
        CHECK(!memcmp(&Out.Cur_Reg.Integral_Cand,&RTE_A.Drive.Ctrl.Cur.Integral,sizeof Old));
    }
    return 0;
}
