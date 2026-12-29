/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file Test_Drive_Admission.c
 * @brief 整机帧准入、反馈边界与调节器复位测试。
 *
 * @note 无参 int 检查函数以 0 表示通过，非零表示失败。
 */

#include "Test_Drive_Internal.h"
#include "StateZero.h"

/** @brief 检查事件准入和时标边界条件。 */
static int Test_Admission_Edges(void)
{
    const Struct_Drive_Cfg Cfg=Product_Cfg_Default();
    Struct_Drive_RTE Blank={0}, RTE;
    Struct_Drive_Out Out_O={0};
    CHECK(Drive_RTE_Init(&RTE,&Cfg,1,0,1)==PE_OK);
    Struct_Drive_In Good=Test_Frame(&RTE,0), Prepared;
    const Struct_Window_State Window_W=PC_Window_Build(&Good);
    for (int i=0;i<5;++i) {
        Struct_Drive_RTE *Target=i==0?NULL:i==1?&Blank:&RTE;
        const Struct_Drive_In *In_F=i==2?NULL:&Good;
        const Struct_Window_State *Window=i==3?NULL:&Window_W;
        Struct_Drive_Out *Out=i==4?NULL:&Out_O;
        CHECK(Drive_RTE_Begin(Target,In_F,Window,Out,&Prepared)==PE_INVALID);
        CHECK(Drive_RTE_Step(Target,In_F,Window,Out)==PE_INVALID);
        CHECK(!RTE.Calls && RTE.PWM.is_Inhibit_Cmd && !Out_O.Flt);
    }
    Drive_RTE_Inhibit(NULL,&Out_O,PE_F_TRIP,0);
    Drive_RTE_Inhibit(&RTE,NULL,PE_F_TRIP,0);
    CHECK(!RTE.Drive.Flt_Latched && !Out_O.Flt);
    for (int k=0;k<11;++k) {
        Struct_Drive_In In=Good;
        switch (k) {
        case 0: In.ADC.Ver=1; break;
        case 1: In.is_Pos_Valid=false; break;
        case 2: In.Theta_Mech=-0.1f; break;
        case 3: In.Theta_Mech=PE_TAU_F; break;
        case 4: case 5: In.Dc_Bus_Volt_Meas[k-4]=NAN; break;
        case 6: In.Identity[5]=0; break;
        case 7: In.Cur_Phs_Meas.X[3]=NAN; break;
        case 8: In.Time.Pos_Time-=Cfg.PWM_Period; break;
        default: In.Time.Sample_Time[k-9]-=Cfg.PWM_Period; break;
        }
        CHECK(Test_Step(&RTE,In,&Out_O)==PE_WAIT && !RTE.is_Acquired && !RTE.Calls && !Out_O.Flt);
    }
    /* 首帧前的低电平资格与新序复位，逐项只破坏一个外部前提。 */
    for (int k=0;k<12;++k) {
        Struct_Drive_RTE RTE_X=RTE;
        Struct_Drive_In In=Good;
        if (!k) In.is_Service_Released=false;
        else In.Trip_Bridge_Mask=1;
        CHECK(Test_Step(&RTE_X,In,&Out_O)==PE_REJECTED && RTE_X.Drive.Flt_Latched);
        In=Test_Frame(&RTE_X,1);
        if (k==1) In.is_Present=false;
        if (k==2) In.Drive_Cmd.is_Valid=false;
        if (k==3) In.Drive_Cmd.Owner=0;
        if (k==4) In.Drive_Cmd.is_Enb=true;
        if (k==5) In.Drive_Cmd.Time-=Cfg.Cmd_Time;
        if (k!=7) CHECK(Test_Step(&RTE_X,In,&Out_O)==PE_REJECTED);
        CHECK(RTE_X.Drive.Drive_Cmd_Edge.is_Low_Rst==(k>=6 && k!=7));
        In=Test_Frame(&RTE_X,2);
        In.Drive_Cmd.is_Rst=true; In.is_Rst_Authorized=k!=6;
        if (k==8) In.Drive_Cmd.Owner++;
        if (k==9) In.Drive_Cmd.Sequence=1;
        if (k==10) In.Drive_Cmd.Sequence=0x80000001U;
        CHECK(Test_Step(&RTE_X,In,&Out_O)==(k==11?PE_WAIT:PE_REJECTED));
        CHECK(!RTE_X.Calls && !RTE_X.Drive.Drive_Cmd_Edge.is_Low_Rst && (RTE_X.Drive.Flt_Latched!=0)==(k!=11));
    }
    CHECK(Test_Step(&RTE,Good,&Out_O)==PE_OK);
    for (int i=0;i<3;++i) {
        Struct_Drive_RTE RTE_X=RTE;
        Struct_Drive_In In=Test_Frame(&RTE_X,1);
        In.Time.Load_Time=In.Now+(i?Cfg.Pred_Time+1:0);
        if (i==2) In.Trip_Bridge_Mask=1;
        CHECK(Test_Step(&RTE_X,In,&Out_O)==PE_REJECTED && RTE_X.Calls==1 && RTE_X.PWM.is_Inhibit_Cmd);
        CHECK(Out_O.Flt==(i==2?PE_F_TRIP:0));
    }
    Good.Trip_Bridge_Mask=1;
    CHECK(Test_Step(&RTE,Good,&Out_O)==PE_DUPLICATE && Out_O.Flt==PE_F_TRIP && RTE.Calls==1);
    return 0;
}

/** @brief 检查反馈有效性和帧身份边界。 */
static int Test_Fbk_Edges(void)
{
    Struct_Drive_RTE RTE;
    Struct_Drive_Out Out;
    CHECK(!Test_Startup(&RTE,&Out,1));
    Struct_Drive_State Missing={.Param={.is_Valid=true}};
    CHECK(!Drive_Ctrl_Param_Matches(&Missing,Param_Active_Get(&RTE)));
    Struct_Drive_In Good=Test_Frame(&RTE,4);
    CHECK(Drive_Ctrl_Step(&RTE.Drive,NULL,&Good,false,&Out)==PE_INVALID);
    const uint32_t Cause[]={PE_F_FRAME|PE_F_BUS|PE_F_SENSOR,PE_F_SERVICE,PE_F_FRAME|PE_F_BUS|PE_F_SENSOR|PE_F_MOTION,
        PE_F_BUS,PE_F_SENSOR,PE_F_SENSOR,PE_F_SPEED};
    for (int j=0;j<7;++j) {
        Struct_Drive_State State=RTE.Drive;
        Struct_Drive_In In=Good;
        if (j==0) { In.ADC.Ver=1; In.ADC.is_Offs_Ready=true; }
        if (j==1) In.is_Service_Released=false;
        if (j==2) In.is_Present=false;
        if (j==3) In.Dc_Bus_Volt_Meas[1]=NAN;
        if (j==4) In.Cur_Phs_Valid_Mask=127;
        if (j==5) In.Cur_Phs_Meas.X[3]=INFINITY;
        if (j==6) In.Theta_Mech=0.099f;
        CHECK(Drive_Ctrl_Step(&State,Param_Active_Get(&RTE),&In,false,&Out)==PE_OK);
        CHECK(!Out.Gate_Req.is_Permit && State.Flt_Latched==Cause[j]);
        CHECK(Out.Flt==Cause[j]);
        if (j==5) CHECK(State.Bad_Phs_Mask==8);
        if (j==6) CHECK(State.Motion.Spd_Prot>3000 && Out.Motion.Spd<10);
    }
    Struct_Drive_Cfg Cfg=Product_Cfg_Default();
    CHECK(Drive_RTE_Init(&RTE,&Cfg,1,0,1)==PE_OK);
    for (uint32_t k=0;k<5;++k) {
        Struct_Drive_In In=Test_Frame(&RTE,k);
        In.is_Offs_OK=k==3;
        In.Drive_Cmd.is_Enb=false;
        CHECK(Drive_Ctrl_Step(&RTE.Drive,Param_Active_Get(&RTE),&In,false,&Out)==PE_OK && !Out.Flt);
        CHECK(Out.e_Mode==(k==0 ? PE_INIT : k<3 ? PE_ADC_CALIB : PE_STANDBY));
    }
    /* 绑定原始采集版本后，运行、预充及待机都不能再接受未校零的反馈。 */
    const Enum_Drive_Mode e_Mode[]={PE_RUN,PE_BOOTSTRAP,PE_STANDBY};
    for (int j=0;j<3;++j) {
        Cfg.is_Bootstrap=j==1;
        CHECK(Drive_RTE_Init(&RTE,&Cfg,1,0,1)==PE_OK);
        RTE.Drive.ADC_Ver=1;
        for (uint32_t k=0;k<=4;++k) {
            Struct_Drive_In In=Test_Frame(&RTE,k);
            In.Drive_Cmd.is_Enb=j!=2 && k>=3;
            In.ADC=(Struct_ADC_Quality){.Inst=1,.Ver=1,.Evt=k,.Sample=k,.Time=In.Now,
                .Received_Mask=255,.Recovery_Mask=255,.is_Offs_Ready=k<4};
            CHECK(Drive_Ctrl_Step(&RTE.Drive,Param_Active_Get(&RTE),&In,false,&Out)==PE_OK);
            if (k==3) CHECK(Out.e_Mode==e_Mode[j] && !Out.Flt);
        }
        CHECK(Out.Flt==PE_F_CONFIG && !Out.Gate_Req.is_Valid);
    }
    return 0;
}

/** @brief 遍历六相有效掩码，区分相别与测量故障，再逐项破坏跳闸后的复位前提。 */
int Test_Admission(void)
{
    Struct_Drive_RTE RTE;
    Struct_Drive_Out Out;
    CHECK(!Test_Startup(&RTE,&Out,1));
    for (uint16_t Mask=0; Mask<64; ++Mask) {
        Struct_Drive_RTE RTE_A = RTE;
        Struct_Drive_In In = Test_Frame(&RTE_A,4);
        In.Cur_Phs_Valid_Mask = Mask;
        CHECK(Test_Step(&RTE_A,In,&Out)==PE_OK && Out.Gate_Req.is_Valid==(Mask==63));
        CHECK(RTE_A.Drive.Bad_Phs_Mask==(63U^Mask));
    }
    for (int i=0; i<6; ++i) {
        Struct_Drive_RTE RTE_A = RTE;
        Struct_Drive_In In = Test_Frame(&RTE_A,4);
        In.Cur_Phs_Meas.X[i] = -18;
        CHECK(Test_Step(&RTE_A,In,&Out)==PE_OK && !Out.Gate_Req.is_Valid && Out.Flt==PE_F_PHASE);
        CHECK(RTE_A.Drive.Over_Phs_Mask==(1U<<i));
        RTE_A = RTE; In = Test_Frame(&RTE_A,4); In.Identity[i]=(uint16_t)((i+1)%6);
        CHECK(Test_Step(&RTE_A,In,&Out)==PE_OK && !Out.Gate_Req.is_Valid && Out.Flt==PE_F_SENSOR);
    }
    Struct_Drive_In In = Test_Frame(&RTE,4);
    In.Trip_Bridge_Mask = 2;
    CHECK(Test_Step(&RTE,In,&Out)==PE_OK && Out.Flt==PE_F_TRIP);
    for (uint32_t k=5; k<8; ++k) {
        In = Test_Frame(&RTE,k);
        In.Drive_Cmd.is_Enb = false;
        if (k==7) {
            for (int i=0;i<3;++i) {
                Struct_Drive_RTE Copy=RTE;
                Struct_Drive_In Rst=In;
                Rst.Drive_Cmd.is_Rst=Rst.is_Rst_Authorized=true;
                if (!i) Rst.Drive_Cmd.is_Enb=true;
                if (i==1) Rst.is_PWM_Inhibited=false;
                if (i==2) Rst.Drive_Cmd.Owner=0;
                CHECK(Test_Step(&Copy,Rst,&Out)==PE_OK && Out.e_Mode==PE_FAILURE && (Out.Flt&PE_F_TRIP));
            }
        }
        In.Drive_Cmd.is_Rst = k==7;
        In.is_Rst_Authorized = true;
        CHECK(Test_Step(&RTE,In,&Out)==PE_OK && !Out.Gate_Req.is_Valid);
    }
    CHECK(Out.e_Mode==PE_INIT && !RTE.Drive.Flt_Latched && RTE.Drive.First_Cause==PE_F_TRIP);
    CHECK(Test_Step(&RTE,Test_Frame(&RTE,8),&Out)==PE_OK && !Out.Gate_Req.is_Valid);
    CHECK(!Test_Admission_Edges());
    CHECK(!Test_Fbk_Edges());
    return 0;
}

/**
 * @brief 从已有积分的运行态比较重复事件保持与带故障撤权，核对退出清零和重启初值。
 *
 * 从速度到期拍的真实提交值分叉，分别验证准入、调节后故障和出口跳闸。
 */
int Test_Reg_Rst(void)
{
    Struct_Drive_Cfg Cfg=Product_Cfg_Default();
    Cfg.Trq_Rate=10000;
    Struct_Drive_RTE Run;
    Struct_Drive_Out Out;
    CHECK(Drive_RTE_Init(&Run,&Cfg,1,0,1)==PE_OK);
    for (uint32_t k=0;k<=9;++k) {
        Struct_Drive_In In=Test_Frame(&Run,k);
        In.Drive_Cmd.e_Src=PE_SPEED;
        In.Drive_Cmd.Target=120;
        In.Cur_Phs_Meas=(Struct_Phs){{0.3f,-0.1f,-0.2f,0,0,0}};
        CHECK(Test_Step(&Run,In,&Out)==PE_OK && !Out.Flt);
    }
    CHECK(Out.Gate_Req.is_Permit && !Test_Run_State(&Run.Drive));
    const Struct_Drive_Out Issued=Out;
    Struct_Drive_In In=Test_Frame(&Run,10);
    In.Drive_Cmd.e_Src=PE_SPEED;
    In.Drive_Cmd.Target=120;
    Struct_Window_State Window=PC_Window_Build(&In);
    ++Window.Load_ID;
    Struct_Drive_RTE RTE=Run;
    CHECK(Drive_RTE_Step(&RTE,&In,&Window,&Out)==PE_REJECTED && RTE.PWM.is_Inhibit_Cmd);
    CHECK(!Out.Flt && RTE.Drive.e_Mode==PE_RUN && RTE.Calls==Run.Calls);
    CHECK(RTE.Drive.Ctrl.Cur.Integral.X[PE_MQ]==Run.Drive.Ctrl.Cur.Integral.X[PE_MQ] && RTE.Drive.Ctrl.Spd.is_Valid);
    for (int Split=0;Split<2;++Split) {
        RTE=Run;
        Struct_Drive_In Missing=In, Prepared;
        Missing.is_Present=false;
        const Enum_Status e_Result=Split ? Drive_RTE_Begin(&RTE,&Missing,&Window,&Out,&Prepared) :
                                      Drive_RTE_Step(&RTE,&Missing,&Window,&Out);
        CHECK(e_Result==PE_REJECTED && RTE.Calls==Run.Calls && RTE.Sample==Run.Sample);
        CHECK(RTE.PWM.is_Inhibit_Cmd && !Out.Gate_Req.is_Permit && !Out.Cur_Cmd.is_Valid && Out.Flt==PE_F_FRAME);
        CHECK(RTE.Drive.e_Mode==PE_FAILURE && RTE.Drive.First_Evt==10 && Test_Stopped(&RTE.Drive));
        CHECK(RTE.Drive.Motion.Time==Run.Drive.Motion.Time && RTE.Drive.Motion.Spd_Ctrl_Fil_2.is_Valid);
        CHECK(Drive_Ctrl_Param_Matches(&RTE.Drive,Param_Active_Get(&RTE)));
        Drive_RTE_Inhibit(&RTE,&Out,PE_F_TRIP,11);
        CHECK(Out.Flt==(PE_F_FRAME|PE_F_TRIP) && RTE.Drive.First_Cause==PE_F_FRAME);
        CHECK(RTE.Drive.First_Evt==10 && Test_Stopped(&RTE.Drive));
    }
    RTE=Run;
    Struct_Drive_In Dup=Test_Frame(&RTE,9);
    CHECK(Test_Step(&RTE,Dup,&Out)==PE_DUPLICATE && !RTE.PWM.is_Inhibit_Cmd && RTE.Drive.Ctrl.Spd.is_Valid);
    Dup.Trip_Bridge_Mask=1;
    CHECK(Test_Step(&RTE,Dup,&Out)==PE_DUPLICATE && RTE.PWM.is_Inhibit_Cmd && Test_Stopped(&RTE.Drive));
    CHECK(Out.Flt==PE_F_TRIP && RTE.Calls==Run.Calls);

    RTE=Run;
    Struct_Drive_In Off=In;
    Off.Drive_Cmd.is_Enb=false;
    CHECK(Test_Step(&RTE,Off,&Out)==PE_OK && Out.e_Mode==PE_STANDBY && !Out.Flt && Test_Stopped(&RTE.Drive));
    CHECK(Out.Cur_Integral_Old.X[PE_MQ]==Run.Drive.Ctrl.Cur.Integral.X[PE_MQ]);
    RTE=Run;
    Struct_Drive_In Late=In;
    Late.Time.Center_Time[0]+=Cfg.Pred_Time;
    CHECK(Test_Step(&RTE,Late,&Out)==PE_OK && !Out.Flt &&
          !Out.Gate_Req.is_Permit && !RTE.Drive.Ctrl.Cur.is_Fbk_Pre_Valid);
    CHECK(RTE.Drive.Ctrl.Cur.Integral.X[PE_MQ]==0 &&
          RTE.Drive.Ctrl.Spd.is_Valid && RTE.Drive.Ctrl.is_Cur_Cmd_Published);

    RTE=Run;
    Struct_Drive_In Trip=In;
    Trip.Trip_Bridge_Mask=2;
    CHECK(Test_Step(&RTE,Trip,&Out)==PE_OK && Out.Flt==PE_F_TRIP && RTE.Drive.Trip_Bridge_Mask==2);
    CHECK(Out.Cur_Integral_Old.X[PE_MQ]==Run.Drive.Ctrl.Cur.Integral.X[PE_MQ] && Test_Stopped(&RTE.Drive));
    CHECK(Test_Step(&RTE,Test_Frame(&RTE,11),&Out)==PE_OK && Out.e_Mode==PE_FAILURE && Test_Stopped(&RTE.Drive));
    CHECK(RTE.Drive.Entered_Time==Trip.Now && RTE.Drive.Motion.Time==1100);

    RTE=Run;
    Out=Issued;
    Drive_RTE_Inhibit(&RTE,&Out,PE_F_TRIP,9);
    CHECK(Out.Gate_Req.is_Permit && Out.Gate_Req.is_Valid &&
          Out.Cur_Cmd.is_Valid && Out.is_Cur_Ctrl_Called && RTE.PWM.is_Inhibit_Cmd);
    CHECK(Out.Cur_Reg.Integral_Cand.X[PE_MQ]==Run.Drive.Ctrl.Cur.Integral.X[PE_MQ] && Test_Stopped(&RTE.Drive));
    CHECK(RTE.Drive.e_Mode==PE_FAILURE && !RTE.Drive.Drive_Cmd_Edge.is_Low_Rst && RTE.Drive.First_Evt==9);
    for (uint32_t k=10;k<=15;++k) {
        Struct_Drive_In In_X=Test_Frame(&RTE,k);
        In_X.Drive_Cmd.is_Enb=k>=14;
        In_X.Drive_Cmd.is_Rst=In_X.is_Rst_Authorized=k==11;
        CHECK(Test_Step(&RTE,In_X,&Out)==PE_OK && RTE.Drive.First_Cause==PE_F_TRIP);
        CHECK(Out.Cur_Integral_Old.X[PE_MQ]==0 && Out.Gate_Req.is_Permit==(k==15));
        if (k<14) CHECK(Test_Stopped(&RTE.Drive));
        if (k==10) CHECK(Out.e_Mode==PE_FAILURE && RTE.Drive.Drive_Cmd_Edge.is_Low_Rst);
        if (k==11) CHECK(Out.e_Mode==PE_INIT && !RTE.Drive.Flt_Latched);
        if (k==14) CHECK(Out.e_Mode==PE_RUN && RTE.Drive.Ctrl.Cur.is_Fbk_Pre_Valid && !Out.is_Cur_Ctrl_Called);
    }
    return 0;
}
