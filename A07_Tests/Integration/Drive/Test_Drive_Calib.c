/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file Test_Drive_Calib.c
 * @brief 标定候选构建、切换时机与版本一致性测试。
 *
 * @note 无参 int 检查函数以 0 表示通过，非零表示失败。
 */

#include "Test_Drive_Internal.h"

/** @brief 检查标定动作、权限和版本的拒绝条件。 */
static int Test_Param_Calib_Edges(void)
{
    Struct_Drive_RTE RTE={0};
    Struct_Drive_Out Out;
    Struct_Drive_Cfg Cfg=Product_Cfg_Default();
    const Enum_Mtr_ID e_Mtr_ID=MTR_DTPPMSM_02;
    Struct_Param_Calib Edit={1,2,1,true,PE_EDIT,0.25f,{{1,1,2,2}},0};
    CHECK(Param_Calib_Req(NULL,Edit)==PE_DENIED && Param_Calib_Req(&RTE,Edit)==PE_DENIED);
    CHECK(Mtr_Select(NULL,e_Mtr_ID,0,true,true)==PE_REJECTED);
    CHECK(Mtr_Select(&RTE,e_Mtr_ID,0,true,true)==PE_REJECTED);
    CHECK(Drive_RTE_Init(&RTE,&Cfg,1,0,1)==PE_OK);
    CHECK(Mtr_Select(&RTE,e_Mtr_ID,0,true,true)==PE_REJECTED);
    for (uint32_t k=0;k<3;++k) CHECK(Test_Step(&RTE,Test_Frame(&RTE,k),&Out)==PE_OK);
    CHECK(Mtr_Select(&RTE,e_Mtr_ID,300,true,false)==PE_REJECTED);
    CHECK(Mtr_Select(&RTE,MTR_NONE,300,true,true)==PE_INVALID);
    for (int i=0;i<PE_AXES;++i) {
        Struct_Drive_RTE RTE_X=RTE;
        Struct_Param_Calib Bad=Edit;
        Bad.Kp.X[i]=-1;
        CHECK(Param_Calib_Step(&RTE_X,Bad)==PE_DENIED && RTE_X.Active.Ver==1);
    }
    Struct_Param_Calib Rate={.Inst=1,.ID=3,.Base=1,.is_Authorized=true,.e_Action=PE_SPEED_RATE,.Spd_Rate=5000};
    for (int i=0;i<3;++i) {
        Struct_Drive_RTE RTE_X=RTE;
        if (i) {
            Struct_Drive_In In=Test_Frame(&RTE_X,3);
            if (i==2) In.Trip_Bridge_Mask=1;
            CHECK(Test_Step(&RTE_X,In,&Out)==PE_OK && Out.e_Mode==(i==1?PE_RUN:PE_FAILURE));
        }
        CHECK(Param_Calib_Step(&RTE_X,Rate)==PE_DENIED);
        if (i==2) CHECK(Mtr_Select(&RTE_X,e_Mtr_ID,400,true,true)==PE_REJECTED);
    }
    Struct_Param_Calib Other=Edit;
    Other.e_Action=(Enum_Param_Calib_Action)99;
    CHECK(Param_Calib_Step(&RTE,Other)==PE_DENIED);
    --Other.ID;
    CHECK(Param_Calib_Req(&RTE,Other)==PE_DENIED && RTE.Param_Calib.ID==2);
    Other=Edit; Other.Base++;
    CHECK(Param_Calib_Req(&RTE,Other)==PE_DENIED);
    Edit.ID=3;
    CHECK(Param_Calib_Step(&RTE,Edit)==PE_IDLE);
    Struct_Param_Calib Apply=Edit;
    Apply.ID++; Apply.e_Action=PE_APPLY;
    CHECK(Param_Calib_Req(&RTE,Apply)==PE_QUEUED);
    for (int i=0;i<8;++i) {
        Struct_Drive_RTE RTE_X=RTE;
        Struct_Drive_In In=Test_Frame(&RTE_X,3);
        if (i<=1) {
            if (i) In.Trip_Bridge_Mask=1;
            CHECK(Test_Step(&RTE_X,In,&Out)==PE_OK);
            CHECK(Param_Calib_Idle_Step(&RTE_X)==PE_DENIED && RTE_X.Active.Ver==1);
            continue;
        }
        CHECK(Param_Calib_Idle_Step(&RTE_X)==PE_READY);
        In.Drive_Cmd.is_Enb=false;
        if (i==2) Drive_RTE_Inhibit(&RTE_X,&Out,PE_F_TRIP,2);
        if (i==3) In.Drive_Cmd.is_Valid=false;
        if (i==4) In.Drive_Cmd.Owner=0;
        if (i==5) { In.Evt=2; In.Trip_Bridge_Mask=1; }
        if (i==6) In.is_PWM_Inhibited=false;
        if (i==7) In.Drive_Cmd.is_Enb=true;
        CHECK(Test_Step(&RTE_X,In,&Out)==(i==5?PE_DUPLICATE:PE_OK));
        CHECK(RTE_X.Param_Calib.e_Status==PE_DENIED && RTE_X.Active.Ver==1);
        if (i==5) CHECK(RTE_X.Calls==3 && Out.Flt==PE_F_TRIP);
        if (i==6) {
            Struct_Param_Calib Retry=Apply;
            ++Retry.ID;
            CHECK(Param_Calib_Step(&RTE_X,Retry)==PE_DENIED && RTE_X.Param_Calib.ID==Retry.ID);
        }
    }
    /* 02 号机零点系数合格，+3 A 时仅 0.5325 N·m/A。失败不能改动原活动组和控制状态。 */
    Cfg=Product_Cfg_Default();
    Cfg.Cur_Cmd_Cfg.Trq_Factor_Min=0.55f;
    Cfg.e_Mtr=e_Mtr_ID;
    CHECK(Drive_RTE_Init(&RTE,&Cfg,1,0,1)==PE_INVALID);
    Cfg.e_Mtr=MTR_DTPPMSM_01;
    CHECK(Drive_RTE_Init(&RTE,&Cfg,1,0,1)==PE_OK);
    for (uint32_t k=0;k<3;++k) CHECK(Test_Step(&RTE,Test_Frame(&RTE,k),&Out)==PE_OK);
    Struct_Drive_RTE Old;
    memcpy(&Old,&RTE,sizeof Old);
    CHECK(Mtr_Select(&RTE,e_Mtr_ID,300,true,true)==PE_INVALID && !memcmp(&RTE,&Old,sizeof Old));
    /* 两种机器的首点因子相差一个单精度间隔。 */
    Cfg.e_Mtr=MTR_DTPPMSM_01;
    Cfg.Cur_Cmd_Cfg.Trq_Factor_Min=0.5999999642372131f;
    CHECK(Drive_RTE_Init(&RTE,&Cfg,1,0,1)==PE_OK);
    for (uint32_t k=0;k<3;++k) CHECK(Test_Step(&RTE,Test_Frame(&RTE,k),&Out)==PE_OK);
    CHECK(Mtr_Select(&RTE,e_Mtr_ID,300,true,true)==PE_INVALID && RTE.Active.Ver==1);
    CHECK(RTE.Active.Cfg.e_Mtr==MTR_DTPPMSM_01);
    return 0;
}

/** @brief 对照草稿、候选与活动参数，核实版本末值和入口故障阻止发布时旧组仍可辨认。 */
int Test_Param_Calib(void)
{
    Struct_Drive_Cfg Cfg = Product_Cfg_Default();
    Struct_Drive_RTE RTE;
    Struct_Drive_Out Out;
    Cfg.e_Mtr = (Enum_Mtr_ID)99;
    CHECK(Drive_RTE_Init(&RTE,&Cfg,1,0,1)==PE_INVALID && RTE.PWM.is_Inhibit_Cmd);
    Cfg = Product_Cfg_Default();
    CHECK(Drive_RTE_Init(&RTE,&Cfg,1,0,1)==PE_OK);
    for (uint32_t k=0;k<3;++k) CHECK(Test_Step(&RTE,Test_Frame(&RTE,k),&Out)==PE_OK);
    Struct_Param_Calib Param_Calib = {1,1,1,true,PE_EDIT,0.3f,{{2,2,2,2}},0};
    CHECK(Param_Calib_Step(&RTE,Param_Calib)==PE_IDLE && RTE.Active.Mtr.Rs==0.1f);
    Param_Calib.ID++; Param_Calib.e_Action=PE_APPLY;
    CHECK(Param_Calib_Step(&RTE,Param_Calib)==PE_READY && RTE.Active.Ver==1);
    Struct_Drive_RTE Interrupted = RTE;
    Struct_Drive_In In = Test_Frame(&RTE,3); In.Drive_Cmd.is_Enb=false;
    Struct_Drive_RTE Staged = RTE;
    Struct_Drive_In Prepared;
    const Struct_Window_State Window = PC_Window_Build(&In);
    CHECK(Drive_RTE_Begin(&Staged,&In,&Window,&Out,&Prepared)==PE_OK && Prepared.Ver==2);
    CHECK(Drive_Ctrl_Step(&Staged.Drive,&Staged.Active,&Prepared,Staged.is_Spd_Due,&Out)==PE_OK);
    CHECK(Drive_RTE_Finish(&Staged,&Prepared,&Window,&Out,PE_OK)==PE_OK && Out.Gate_Req.Ver==2);
    CHECK(Drive_RTE_Step(&RTE,&In,&Window,&Out)==PE_OK && RTE.Param_Calib.e_Status==PE_APPLIED && RTE.Active.Ver==2);
    CHECK(In.Ver==1 && !Out.Flt && RTE.Calls==Staged.Calls);
    CHECK(RTE.Param_Calib.Applied_Evt==3 && RTE.Active.Mtr.Rs==0.3f && Out.Gate_Req.Ver==2);
    CHECK(Param_Calib_Step(&RTE,Param_Calib)==PE_APPLIED && RTE.Active.Ver==2);
    CHECK(Staged.Param_Calib.Applied_Evt==3 && Staged.Active.Mtr.Rs==0.3f);
    CHECK(Staged.Active.Gain.Kp.X[0]==2 && Staged.Cnt==RTE.Cnt);
    Struct_Drive_RTE Scratch = RTE;
    Struct_Param_Calib Edit = {.Inst=1,.ID=3,.Base=2,.is_Authorized=true,.e_Action=PE_DEFAULTS};
    CHECK(Param_Calib_Step(&Scratch,Edit)==PE_IDLE && Scratch.Param_Calib.Pending.Mtr.Rs==0.1f);
    CHECK(Scratch.Param_Calib.Pending.Gain.Kp.X[0]==1 && Scratch.Active.Gain.Kp.X[0]==2);
    Edit.ID++; Edit.e_Action=PE_DISCARD;
    CHECK(Param_Calib_Step(&Scratch,Edit)==PE_IDLE && Scratch.Param_Calib.Pending.Mtr.Rs==0.3f);
    Edit.ID++; Edit.e_Action=PE_SAVE;
    CHECK(Param_Calib_Step(&Scratch,Edit)==PE_UNSUPPORTED && Scratch.Active.Ver==2);
    for (int i=0;i<3;++i) {
        Edit.ID++; Edit.e_Action=PE_EDIT;
        Edit.Rs=i==0 ? 0 : (i==1 ? -1 : NAN);
        CHECK(Param_Calib_Step(&Scratch,Edit)==PE_DENIED);
        Edit.ID++; Edit.e_Action=PE_APPLY;
        CHECK(Param_Calib_Step(&Scratch,Edit)==PE_DENIED && Scratch.Active.Ver==2);
    }
    /* 独立初始化的末版夹具，进入事务前已绑定，无拍中写入。 */
    Struct_Drive_RTE Last;
    CHECK(Drive_RTE_Init(&Last,&Cfg,1,0,1)==PE_OK);
    CHECK(ASW_Param_Build(&Cfg,UINT32_MAX,&Last.Active));
    CHECK(Drive_Ctrl_Init(&Last.Drive,1,&Last.Active)==PE_OK);
    for (uint32_t k=0;k<3;++k) CHECK(Test_Step(&Last,Test_Frame(&Last,k),&Out)==PE_OK);
    Edit.Base=UINT32_MAX; Edit.ID++; Edit.e_Action=PE_DISCARD;
    CHECK(Param_Calib_Step(&Last,Edit)==PE_IDLE);
    Edit.ID++; Edit.e_Action=PE_APPLY;
    CHECK(Param_Calib_Step(&Last,Edit)==PE_DENIED && Last.Active.Ver==UINT32_MAX);
    Edit.ID++; Edit.e_Action=PE_SPEED_RATE; Edit.Spd_Rate=5000;
    CHECK(Param_Calib_Step(&Last,Edit)==PE_DENIED && Last.Active.Ver==UINT32_MAX);
    CHECK(Mtr_Select(&Last,MTR_DTPPMSM_02,300,true,true)==PE_REJECTED);
    In.Trip_Bridge_Mask = 1;
    CHECK(Test_Step(&Interrupted,In,&Out)==PE_OK && Interrupted.Param_Calib.e_Status==PE_DENIED);
    CHECK(Interrupted.Active.Ver==1 && Interrupted.Active.Mtr.Rs==0.1f);
    CHECK(Mtr_Select(&RTE,MTR_DTPPMSM_02,400,false,true)==PE_REJECTED);
    CHECK(Mtr_Select(&RTE,MTR_DTPPMSM_02,400,true,true)==PE_OK && !RTE.is_Acquired);
    CHECK(NEAR(RTE.Active.Mtr.Inductance.X[0],0.0025) && NEAR(RTE.Active.Mtr.Inductance.X[3],0.002));
    for (uint32_t k=4;k<7;++k) {
        In=Test_Frame(&RTE,k); In.Drive_Cmd.is_Enb=false;
        CHECK(Test_Step(&RTE,In,&Out)==PE_OK && !Out.Gate_Req.is_Valid);
    }
    CHECK(Mtr_Select(&RTE,MTR_DTPPMSM_01,700,true,true)==PE_OK);
    CHECK(RTE.Active.Mtr.Rs==0.1f && RTE.Active.Ver==4);
    /* 已清锁后换机，保留首因对，清本轮桥别和接管历史。 */
    for (uint32_t k=7;k<=14;++k) {
        In=Test_Frame(&RTE,k);
        In.Drive_Cmd.is_Enb=k==10;
        In.Trip_Bridge_Mask=k==10 ? 2 : 0;
        In.Drive_Cmd.is_Rst=In.is_Rst_Authorized=k==12;
        CHECK(Test_Step(&RTE,In,&Out)==PE_OK);
    }
    CHECK(RTE.Drive.e_Mode==PE_STANDBY && RTE.Drive.Trip_Bridge_Mask==2 && RTE.Cnt && RTE.is_Acquired);
    const uint32_t Calls=RTE.Calls;
    CHECK(Mtr_Select(&RTE,MTR_DTPPMSM_02,1500,true,true)==PE_OK);
    CHECK(!RTE.Cnt && !RTE.is_Acquired && !RTE.is_Spd_Due && RTE.Start_Time==1500 && RTE.Calls==Calls);
    CHECK(RTE.Drive.First_Evt==10 && RTE.Drive.First_Cause==PE_F_TRIP && !RTE.Drive.Trip_Bridge_Mask);
    CHECK(!RTE.Drive.Motion.is_Pos_Seen && Drive_Ctrl_Param_Matches(&RTE.Drive,&RTE.Active));
    CHECK(RTE.Param_Calib.Pending.Ver==RTE.Active.Ver && RTE.Active.Ver==5);
    CHECK(!Test_Param_Calib_Edges());
    return 0;
}

/** @brief 跨拍保持排队请求，在采用事件同时核对活动版、派生版、参数许可和回执时标。 */
int Test_Publication(void)
{
    const Struct_Drive_Cfg Cfg = Product_Cfg_Default();
    Struct_Drive_RTE RTE;
    Struct_Drive_Out Out;
    CHECK(Drive_RTE_Init(&RTE,&Cfg,1,0,1)==PE_OK);
    for (uint32_t k=0; k<3; ++k) CHECK(Test_Step(&RTE,Test_Frame(&RTE,k),&Out)==PE_OK);
    Struct_Param_Calib Param_Calib = {2,1,1,true,PE_EDIT,0.3f,{{2,2,2,2}},0};
    CHECK(Param_Calib_Req(&RTE,Param_Calib)==PE_DENIED);
    Param_Calib.Inst=1; Param_Calib.is_Authorized=false;
    CHECK(Param_Calib_Req(&RTE,Param_Calib)==PE_DENIED);
    Param_Calib.is_Authorized=true; Param_Calib.ID=0;
    CHECK(Param_Calib_Req(&RTE,Param_Calib)==PE_DENIED);
    Param_Calib.ID=1; Param_Calib.Base=2;
    CHECK(Param_Calib_Req(&RTE,Param_Calib)==PE_DENIED);
    Param_Calib.Base=1; Param_Calib.Kp.X[3]=NAN;
    CHECK(Param_Calib_Step(&RTE,Param_Calib)==PE_DENIED);
    Param_Calib.ID++; Param_Calib.e_Action=PE_APPLY;
    CHECK(Param_Calib_Step(&RTE,Param_Calib)==PE_DENIED && Drive_Ctrl_Param_Matches(&RTE.Drive,&RTE.Active));
    Param_Calib.ID++; Param_Calib.e_Action=PE_EDIT; Param_Calib.Kp.X[3]=2;
    CHECK(Param_Calib_Req(&RTE,Param_Calib)==PE_QUEUED);
    Param_Calib.Kp.X[3]=9;
    Param_Calib.ID++;
    CHECK(Param_Calib_Req(&RTE,Param_Calib)==PE_DENIED);
    CHECK(Mtr_Select(&RTE,MTR_DTPPMSM_02,300,true,true)==PE_REJECTED);
    for (uint32_t k=3; k<6; ++k) {
        CHECK(Test_Step(&RTE,PC_Frame_Build(&RTE,k,k*100,Test_Bus,3),&Out)==PE_OK && Out.e_Mode==PE_STANDBY);
        CHECK(RTE.Active.Ver==1 && RTE.Calls==k+1 && RTE.Param_Calib.e_Status==PE_QUEUED);
    }
    CHECK(Param_Calib_Idle_Step(&RTE)==PE_IDLE && RTE.Param_Calib.Pending.Gain.Kp.X[3]==2);
    Param_Calib.e_Action=PE_APPLY;
    CHECK(Param_Calib_Step(&RTE,Param_Calib)==PE_READY && RTE.Active.Ver==1 && RTE.Drive.Param.Ver==1);
    CHECK(RTE.Param_Calib.Pending.Ver==2 && RTE.Param_Calib.Pending.Derived_Ver==2);
    CHECK(Param_Calib_Req(&RTE,Param_Calib)==PE_READY);
    Struct_Param_Calib Conflict=Param_Calib;
    Conflict.e_Action=PE_DISCARD;
    CHECK(Param_Calib_Req(&RTE,Conflict)==PE_DENIED);
    --Conflict.ID;
    CHECK(Param_Calib_Req(&RTE,Conflict)==PE_DENIED);
    CHECK(Mtr_Select(&RTE,MTR_DTPPMSM_02,600,true,true)==PE_REJECTED);
    CHECK(RTE.Param_Calib.Pending.Cfg.e_Mtr==Cfg.e_Mtr && RTE.Param_Calib.Pending.Cfg.Kp.X[3]==2);
    for (int i=0;i<11;++i) {
        Struct_Drive_RTE RTE_B=RTE;
        Struct_Drive_In In=PC_Frame_Build(&RTE_B,6,600,Test_Bus,3);
        if (i>=7) {
            const int j=(i-7)%2;
            In.Dc_Bus_Volt_Meas[j]=i<9 ? Cfg.Common_Flt.Dc_Bus_Under_Volt :
                                         Cfg.Common_Flt.Dc_Bus_Over_Volt;
        }
        if (i==0) In.Trip_Bridge_Mask=1;
        if (i==1) In.is_Service_Released=false;
        if (i==2) In.is_PWM_Inhibited=false;
        if (i==3) In.Drive_Cmd.is_Enb=true;
        if (i==4) In.Cur_Phs_Meas.X[5]=Cfg.Release;
        if (i==5) In.Dc_Bus_Volt_Meas[1]=Cfg.Common_Flt.Dc_Bus_Over_Volt;
        if (i==6) In.Cur_Phs_Valid_Mask=31;
        CHECK(Test_Step(&RTE_B,In,&Out)==PE_OK && RTE_B.Param_Calib.e_Status==PE_DENIED);
        CHECK(RTE_B.Active.Ver==1 && Drive_Ctrl_Param_Matches(&RTE_B.Drive,&RTE_B.Active) && RTE_B.PWM.is_Inhibit_Cmd);
        if (i==0) CHECK(Out.Flt==PE_F_TRIP && !Out.Gate_Req.is_Permit);
        if (i==1) {
            CHECK(Out.Flt==PE_F_SERVICE);
            CHECK(Test_Step(&RTE_B,PC_Frame_Build(&RTE_B,7,700,Test_Bus,3),&Out)==PE_OK);
            Struct_Drive_In Rst=PC_Frame_Build(&RTE_B,8,800,Test_Bus,3);
            Rst.Drive_Cmd.is_Rst=Rst.is_Rst_Authorized=true;
            CHECK(Test_Step(&RTE_B,Rst,&Out)==PE_OK && Out.Flt==PE_F_SERVICE && RTE_B.PWM.is_Inhibit_Cmd);
        }
    }
    CHECK(Test_Step(&RTE,PC_Frame_Build(&RTE,6,600,Test_Bus,3),&Out)==PE_OK && RTE.Param_Calib.e_Status==PE_APPLIED);
    CHECK(RTE.Active.Mtr.Rs==0.3f && RTE.Active.Gain.Kp.X[3]==2 && Out.Gate_Req.Ver==2);
    CHECK(RTE.Param_Calib.Applied_Evt==6 && RTE.Drive.Param.Ver==2 && RTE.Active.Derived_Ver==2);
    CHECK(Mtr_Select(&RTE,MTR_DTPPMSM_02,700,true,true)==PE_OK);
    CHECK(RTE.Drive.Param.e_Mtr==MTR_DTPPMSM_02 && RTE.Drive.Param.Ver==3 && !RTE.is_Acquired);
    return 0;
}

/** @brief 在速度任务之间申请收紧斜率，区分准入前故障拒绝与采用后撤权保留新版。 */
int Test_Rate_Update(void)
{
    const Struct_Drive_Cfg Cfg = Product_Cfg_Default();
    Struct_Drive_RTE RTE;
    Struct_Drive_Out Out;
    CHECK(Drive_RTE_Init(&RTE,&Cfg,1,0,1)==PE_OK);
    for (uint32_t k=0; k<9; ++k) {
        Struct_Drive_In In = Test_Frame(&RTE,k);
        In.Drive_Cmd.e_Src = PE_SPEED;
        In.Drive_Cmd.Target = 120;
        CHECK(Test_Step(&RTE,In,&Out)==PE_OK && !Out.is_Spd_Ctrl_Called);
    }
    Struct_Param_Calib Param_Calib = {1,1,1,true,PE_EDIT,0.3f,{{2,2,2,2}},0};
    CHECK(Param_Calib_Step(&RTE,Param_Calib)==PE_IDLE);
    Param_Calib.ID++; Param_Calib.e_Action=PE_APPLY;
    CHECK(Param_Calib_Step(&RTE,Param_Calib)==PE_DENIED);
    Param_Calib.ID++; Param_Calib.e_Action=PE_SPEED_RATE; Param_Calib.Spd_Rate=5000;
    CHECK(Param_Calib_Step(&RTE,Param_Calib)==PE_DENIED);
    Param_Calib = (Struct_Param_Calib){.Inst=1,.ID=4,.Base=1,.is_Authorized=true,
                        .e_Action=PE_SPEED_RATE,.Spd_Rate=20000};
    for (int i=0;i<PE_AXES;++i) {
        Struct_Drive_RTE Test=RTE;
        Struct_Param_Calib Trial=Param_Calib;
        Trial.Spd_Rate=5000;
        Trial.Kp.X[i]=1;
        CHECK(Param_Calib_Step(&Test,Trial)==PE_DENIED && Test.Active.Ver==1);
    }
    const float Rates[]={0,-1,NAN,INFINITY,nextafterf(Cfg.Spd_Rate,INFINITY),
                         nextafterf(0,1),Cfg.Spd_Rate};
    for (int j=0;j<7;++j) {
        Struct_Drive_RTE Test=RTE;
        Struct_Param_Calib Trial=Param_Calib;
        Trial.ID++;
        Trial.Spd_Rate=Rates[j];
        CHECK(Param_Calib_Step(&Test,Trial)==(j==6 ? PE_READY : PE_DENIED));
    }
    CHECK(Param_Calib_Step(&RTE,Param_Calib)==PE_DENIED);
    Param_Calib.ID++; Param_Calib.Spd_Rate=5000;
    CHECK(Param_Calib_Req(&RTE,Param_Calib)==PE_QUEUED);
    Struct_Drive_RTE Late = RTE;
    CHECK(Param_Calib_Idle_Step(&RTE)==PE_READY && RTE.Active.Ver==1);
    Struct_Drive_RTE Pre = RTE, After = RTE;
    Struct_Drive_In In = Test_Frame(&RTE,9);
    In.Drive_Cmd.e_Src = PE_SPEED;
    In.Drive_Cmd.Target = 120;
    Struct_Window_State Window = PC_Window_Build(&In);
    Window.Flt = PE_F_TRIP;
    CHECK(Drive_RTE_Step(&Pre,&In,&Window,&Out)==PE_OK && Out.Flt==PE_F_TRIP);
    CHECK(Pre.Param_Calib.e_Status==PE_DENIED && Pre.Active.Ver==1 && !Out.Gate_Req.is_Valid);
    Window.Flt = 0; Window.PWM_Available_Mask = 0;
    CHECK(Drive_RTE_Step(&After,&In,&Window,&Out)==PE_OK && !Out.Flt);
    CHECK(After.Active.Ver==2 && After.Param_Calib.e_Status==PE_APPLIED && After.PWM.is_Inhibit_Cmd);
    Drive_RTE_Inhibit(&After,&Out,PE_F_TRIP,9);
    CHECK(After.Active.Ver==2 && After.Param_Calib.e_Status==PE_APPLIED && After.PWM.is_Inhibit_Cmd);
    CHECK(Out.Flt==PE_F_TRIP && Out.e_Mode==PE_FAILURE);
    CHECK(Out.is_Spd_Ctrl_Called && Out.Cur_Cmd.is_Valid &&
          !After.Drive.Ctrl.Spd.is_Valid && !After.Drive.Ctrl.is_Cur_Cmd_Published);
    CHECK(Test_Step(&RTE,In,&Out)==PE_OK && Out.is_Spd_Ctrl_Called && Out.Cur_Cmd.Origin==9);
    CHECK(RTE.Param_Calib.Applied_Evt==9 && Out.Cur_Cmd.Ver==2 && Out.Gate_Req.Ver==2);
    CHECK(NEAR(RTE.Drive.Ctrl.Spd.Spd_Ramp,5) && RTE.Calls==10 && RTE.Active.Gain.Kp.X[0]==1);
    CHECK(RTE.Active.Mtr.Rs==0.1f && RTE.Active.Cfg.Spd_Rate==5000);
    CHECK(RTE.Active.Spd_Inc==5000*RTE.Active.Spd_Ts);
    CHECK(Test_Step(&Late,In,&Out)==PE_OK && Out.is_Spd_Ctrl_Called && NEAR(Late.Drive.Ctrl.Spd.Spd_Ramp,10));
    CHECK(Param_Calib_Idle_Step(&Late)==PE_READY);
    for (int i=0;i<11;++i) {
        Struct_Drive_RTE Wait=Late;
        Struct_Drive_In Changed=Test_Frame(&Wait,10);
        Changed.Drive_Cmd.e_Src=PE_SPEED;
        Changed.Drive_Cmd.Target=120;
        if (i==0) Changed.Drive_Cmd.e_Src=PE_TORQUE;
        if (i==1) Changed.Drive_Cmd.is_Enb=false;
        if (i==2) Changed.Drive_Cmd.is_Rst=true;
        if (i==3) Changed.Drive_Cmd.Time-=Cfg.Cmd_Time;
        if (i==4) Changed.Drive_Cmd.Owner++;
        if (i==5) Changed.is_Service_Released=false;
        if (i==6) Changed.Cur_Phs_Valid_Mask=31;
        if (i==7) Changed.Time.Pos_Time-=Cfg.PWM_Period;
        if (i==8) Changed.Drive_Cmd.Target=NAN;
        if (i==9 || i==10) Changed.Drive_Cmd.Trq_Lim.Low=1;
        if (i==10) Changed.Drive_Cmd.Time-=Cfg.Cmd_Time;
        CHECK(Test_Step(&Wait,Changed,&Out)==PE_OK && Wait.Param_Calib.e_Status==PE_DENIED);
        CHECK(Wait.Active.Ver==1 && !Out.is_Spd_Ctrl_Called);
        if (i==3) CHECK(Out.Flt==PE_F_LINK);
        if (i>=8) CHECK(Out.Flt==(i==10 ? PE_F_LINK : 0) &&
                        !Out.Cur_Cmd.is_Valid && !Out.Gate_Req.is_Valid && Wait.PWM.is_Inhibit_Cmd);
    }
    for (uint32_t k=10; k<=19; ++k) {
        In = Test_Frame(&Late,k);
        In.Drive_Cmd.e_Src = PE_SPEED;
        In.Drive_Cmd.Target = 120;
        CHECK(Test_Step(&Late,In,&Out)==PE_OK && !Out.Flt && Out.is_Spd_Ctrl_Called==(k==19));
        CHECK(Late.Calls==k+1 && Out.Gate_Req.Ver==(k==19 ? 2U : 1U));
    }
    CHECK(Late.Param_Calib.Applied_Evt==19 && Late.Param_Calib.e_Status==PE_APPLIED);
    CHECK(NEAR(Late.Drive.Ctrl.Spd.Spd_Ramp,15) && Out.Cur_Cmd.Origin==19 && Out.Cur_Cmd.Ver==2);
    return 0;
}
