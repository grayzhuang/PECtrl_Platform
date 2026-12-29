/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file Test_Drive_Calib.c
 * @brief 标定候选构建、切换时机与版本一致性测试。
 *
 * @note 无参 int 检查函数以 0 表示通过，非零表示失败。
 */

#include "Test_Drive_Internal.h"
#include "Drive_Ctrl_Internal.h"
#include "F28335_Target.h"
#include <float.h>

#if PE_CCS_TUNE
/** @brief 从真实 RAM 编辑区入队，经过目标计算和出口，按编号核实冻结、取消和出口跳闸优先级。 */
static int Test_CCS_Tune(void)
{
    Struct_F28335_Target Target={0};
    const Struct_Drive_Cfg Cfg=Product_Cfg_Default();
    CHECK(F28335_Target_Init(&Target,&Cfg)==PE_OK);
    volatile Struct_Param_Tune *Tune=&Target.Param_Tune;
    CHECK(Tune->Req.Base_Ver==1 && Tune->Req.Edit.Cur_Ki.X[1]==1000 && Tune->Ack.Active_Ver==1);
    for (uint32_t k=0;k<4;++k) {
        Struct_Drive_In In=Test_Frame(&Target.RTE,k);
        CHECK(F28335_Target_PWM_Step(&Target,In.Now,&In)==PE_OK);
        F28335_Target_Finish(&Target,0);
    }
    Tune->Req.Action=PE_PI_TUNE;
    Tune->Req.Field_Mask=2;
    Tune->Req.Edit.Cur_Kp.X[1]=1.125f;
    Tune->Req.Submit=1;
    F28335_Param_Tune_Step(&Target);
    CHECK(Tune->Ack.Status==PE_DENIED && Tune->Ack.Reason==PE_TUNE_BAD_ID && !Tune->Req.Submit);
    Tune->Req.Req_ID=7;
    Tune->Req.Action=PE_SPEED_RATE;
    Tune->Req.Submit=1;
    F28335_Param_Tune_Step(&Target);
    CHECK(Tune->Ack.Status==PE_DENIED && Tune->Ack.Reason==PE_TUNE_BAD_FIELD && !Tune->Req.Submit);
    Tune->Req.Action=PE_PI_TUNE;
    F28335_Param_Tune_Step(&Target);
    CHECK(!Target.RTE.Param_Calib.ID && Tune->Ack.Req_ID==7 && Tune->Ack.Status==PE_DENIED);
    Tune->Req.Submit=1;
    F28335_Param_Tune_Step(&Target);
    CHECK(Tune->Ack.Status==PE_QUEUED && Tune->Ack.Req_ID==7);
    Tune->Req.Edit.Cur_Kp.X[1]=4;
    CHECK(Param_Calib_Idle_Step(&Target.RTE)==PE_READY);
    F28335_Param_Tune_Step(&Target);
    CHECK(Tune->Req.Submit==1 && Tune->Ack.Status==PE_READY && Tune->Ack.Active_Ver==1);
    for (int i=0;i<4;++i) {
        Struct_F28335_Target Trial=Target;
        Struct_Drive_In In=Test_Frame(&Trial.RTE,4);
        if (i==1) {
            Trial.Param_Tune.Req.Submit=2;
            F28335_Param_Tune_Step(&Trial);
        }
        CHECK(F28335_Target_PWM_Step(&Trial,In.Now,&In)==PE_OK && Trial.Out.Gate_Req.Ver==1);
        CHECK(Trial.RTE.Param_Calib.e_Status==PE_READY && Param_Active_Get(&Trial.RTE)->Ver==1);
        F28335_Target_Finish(&Trial,i==2 ? 8 : 0);
        if (i==3) Trial.Param_Tune.Req.Submit=2;
        F28335_Param_Tune_Step(&Trial);
        const Struct_Param_Tune_Ack Ack=Trial.Param_Tune.Ack;
        CHECK(!Trial.Param_Tune.Req.Submit && Ack.Req_ID==7);
        /* JTAG 撤销写入晚于 Idle 清零时，同一请求的终态和采用事件仍应可读。 */
        Trial.Param_Tune.Req.Submit=2;
        F28335_Param_Tune_Step(&Trial);
        CHECK(!Trial.Param_Tune.Req.Submit && Trial.Param_Tune.Ack.Req_ID==Ack.Req_ID);
        CHECK(Trial.Param_Tune.Ack.Status==Ack.Status && Trial.Param_Tune.Ack.Reason==Ack.Reason);
        CHECK(Trial.Param_Tune.Ack.Active_Ver==Ack.Active_Ver && Trial.Param_Tune.Ack.Applied_Evt==Ack.Applied_Evt);
        CHECK(Trial.RTE.Param_Calib.e_Status==Ack.Status && Trial.RTE.Param_Calib.ID==7);
        if (i==1 || i==2) {
            CHECK(Ack.Status==PE_DENIED && Ack.Active_Ver==1 && !Ack.Applied_Evt);
            CHECK(Ack.Reason==(i==1 ? PE_TUNE_CANCELLED : PE_TUNE_FAULT));
            CHECK(Param_Active_Get(&Trial.RTE)->Gain.Kp.X[1]==1);
            if (i==2) CHECK(Trial.RTE.PWM.is_Inhibit_Cmd && Trial.Out.Flt==PE_F_TRIP);
        } else {
            CHECK(Ack.Status==PE_APPLIED && Ack.Active_Ver==2 && Ack.Applied_Evt==4);
            CHECK(Param_Active_Get(&Trial.RTE)->Gain.Kp.X[1]==1.125f);
            Trial.Param_Tune.Req.Submit=1;
            F28335_Param_Tune_Step(&Trial);
            CHECK(Trial.Param_Tune.Ack.Status==PE_APPLIED && Trial.Param_Tune.Ack.Applied_Evt==4);
            Trial.Param_Tune.Req.Req_ID++;
            Trial.Param_Tune.Req.Base_Ver=2;
            Trial.Param_Tune.Req.Submit=2;
            F28335_Param_Tune_Step(&Trial);
            CHECK(Trial.Param_Tune.Ack.Status==PE_DENIED && Trial.RTE.Param_Calib.ID==7);
            Trial.Param_Tune.Req.Base_Ver=1;
            Trial.Param_Tune.Req.Submit=1;
            F28335_Param_Tune_Step(&Trial);
            CHECK(Trial.Param_Tune.Ack.Reason==PE_TUNE_BAD_VER && !Trial.Param_Tune.Req.Submit);
        }
    }
    CHECK(Target.Param_Tune.Req.Submit==1 && Param_Active_Get(&Target.RTE)->Ver==1);
    return 0;
}
#endif

/** @brief 直接给出四轴非零正负误差，验证迁移不重复积分、速度误差用反馈且末项溢出不部分写回。 */
static int Test_PI_Migration(void)
{
    Struct_Mtr_Ctrl_State Ctrl={0};
    Struct_Drive_Out Out={0};
    const Struct_Axes Change={{0.5f,-1,0.25f,-0.5f}};
    Ctrl.Cur.Integral=(Struct_Axes){{2,3,4,5}};
    Ctrl.Spd.Integral=1;
    Ctrl.Spd.Spd_Ramp=42;
    Out.Spd_Fbk=47;
    Out.Cur_Cmd.Point.Cur=(Struct_Axes){{3,1,-1,2}};
    Out.Cur_Fbk=(Struct_Axes){{1,3,3,-2}};
    CHECK(!PI_State_Migrate(&Ctrl,&Out,&Change,FLT_MAX));
    CHECK(Ctrl.Spd.Integral==1 && Ctrl.Cur.Integral.X[0]==2 && Ctrl.Cur.Integral.X[3]==5);
    CHECK(PI_State_Migrate(&Ctrl,&Out,&Change,0.125f));
    CHECK(Ctrl.Cur.Integral.X[0]==1 && Ctrl.Cur.Integral.X[1]==1 &&
          Ctrl.Cur.Integral.X[2]==5 && Ctrl.Cur.Integral.X[3]==7 && Ctrl.Spd.Integral==1.625f);
    return 0;
}

/** @brief 与无调参副本同拍比较，逐项检查冻结、掩码、等待、撤权、逆向切换和新积分步长。 */
static int Test_Current_Tune(void)
{
    Struct_Drive_RTE RTE;
    Struct_Drive_Out Out, Old;
    CHECK(!Test_Startup(&RTE,&Out,1));
    RTE.Drive.Ctrl.Cur.Integral.X[PE_MQ]=3;
    Struct_Param_Calib Req={.Inst=1,.ID=1,.Base=1,.is_Authorized=true,.e_Action=PE_PI_TUNE,
        .Field_Mask=0x22,.Kp={{NAN,1.2f}},.Ki={{0,500}}};
    for (int i=0;i<11;++i) {
        Struct_Drive_RTE Bad=RTE;
        Struct_Param_Calib Try=Req;
        if (i==0) Try.Field_Mask=0;
        if (i==1) Try.Field_Mask|=PE_TUNE_RS;
        if (i==2) Try.Field_Mask|=PE_TUNE_SPD_RATE;
        if (i==3) Try.Rs=0.1f;
        if (i==4) Try.Kp.X[PE_MQ]=INFINITY;
        if (i==5) Try.Ki.X[PE_MQ]=-1;
        if (i==6) Try.Kp.X[PE_MQ]=7;
        if (i==7) Try.Ki.X[PE_MQ]=NAN;
        if (i==8) Try.Field_Mask=PE_TUNE_SPD;
        if (i==9) Try.Field_Mask=0x8000;
        if (i==10) Try.Spd_Rate=1;
        CHECK(Param_Calib_Step(&Bad,Try)==PE_DENIED && Param_Active_Get(&Bad)->Ver==1);
        CHECK(Bad.Param_Calib.Reason==(i==8 ? PE_TUNE_BAD_MODE :
              (i>=4 && i<=7 ? PE_TUNE_BAD_VALUE : PE_TUNE_BAD_FIELD)));
    }
    Struct_Drive_RTE Ref=RTE;
    CHECK(Param_Calib_Req(&RTE,Req)==PE_QUEUED);
    /* 用真实的禁用和重新使能跨过一次排队，来源和所有者虽相同，旧请求仍须失效。 */
    Struct_Drive_RTE Restart=RTE;
    Struct_Drive_In Stop=Test_Frame(&Restart,4);
    Stop.Drive_Cmd.is_Enb=false;
    CHECK(Test_Step(&Restart,Stop,&Out)==PE_OK && Out.e_Mode==PE_STANDBY);
    CHECK(Test_Step(&Restart,Test_Frame(&Restart,5),&Out)==PE_OK && Out.e_Mode==PE_RUN);
    CHECK(Param_Calib_Idle_Step(&Restart)==PE_READY);
    CHECK(Test_Step(&Restart,Test_Frame(&Restart,6),&Out)==PE_OK && Restart.Param_Calib.e_Status==PE_DENIED);
    CHECK(Param_Active_Get(&Restart)->Ver==1 && Restart.Param_Calib.Reason==PE_TUNE_STOPPED);
    Req.Kp.X[PE_MQ]=4;
    CHECK(Param_Calib_Idle_Step(&RTE)==PE_READY && RTE.Param_Bank.Active_Idx==0);
    CHECK(Param_Active_Get(&RTE)->Gain.Kp.X[PE_MQ]==1 && RTE.Drive.Ctrl.Cur.Integral.X[PE_MQ]==3);
    Struct_Drive_RTE Staged=RTE;
    const Struct_Drive_In Input=Test_Frame(&Staged,4);
    const Struct_Window_State Window=PC_Window_Build(&Input);
    Struct_Drive_In Prepared;
    CHECK(Drive_RTE_Begin(&Staged,&Input,&Window,&Out,&Prepared)==PE_OK && Prepared.Ver==1);
    CHECK(Drive_Ctrl_Step(&Staged.Drive,Param_Active_Get(&Staged),&Prepared,Staged.is_Spd_Due,&Out)==PE_OK);
    CHECK(Staged.Param_Calib.e_Status==PE_READY && NEAR(Staged.Drive.Ctrl.Cur.Integral.X[PE_MQ],3.2));
    CHECK(Drive_RTE_Finish(&Staged,&Prepared,&Window,&Out,PE_OK)==PE_OK && Out.Gate_Req.Ver==1);
    CHECK(Staged.Param_Calib.e_Status==PE_APPLIED && NEAR(Staged.Drive.Ctrl.Cur.Integral.X[PE_MQ],2.8));
    for (int i=0;i<4;++i) {
        Struct_Drive_RTE Trial=RTE;
        Struct_Drive_In In=Test_Frame(&Trial,4);
        if (i==0) In.Drive_Cmd.Owner++;
        if (i==1) In.Trip_Bridge_Mask=2;
        if (i==2) Trial.Param_Calib.Cancel=1;
        if (i==3) Trial.Drive.Ctrl.Cur.Integral.X[PE_MQ]=23;
        CHECK(Test_Step(&Trial,In,&Out)==PE_OK && Param_Active_Get(&Trial)->Ver==1);
        if (i==3) {
            CHECK(Trial.Param_Calib.e_Status==PE_READY && Trial.Param_Calib.Reason==PE_TUNE_WAIT_LIMIT);
            CHECK(Out.Cur_Reg.PI_Lim_Mask & 2U);
            Trial.Drive.Ctrl.Cur.Integral.X[PE_MQ]=3;
            CHECK(Test_Step(&Trial,Test_Frame(&Trial,5),&Out)==PE_OK && Trial.Param_Calib.Applied_Evt==5);
        } else CHECK(Trial.Param_Calib.e_Status==PE_DENIED);
        if (i==2) CHECK(Trial.Param_Calib.Reason==PE_TUNE_CANCELLED && NEAR(Trial.Drive.Ctrl.Cur.Integral.X[PE_MQ],3.2));
    }
    CHECK(Test_Step(&Ref,Test_Frame(&Ref,4),&Old)==PE_OK && Test_Step(&RTE,Test_Frame(&RTE,4),&Out)==PE_OK);
    CHECK(Out.Gate_Req.Ver==1 && NEAR(Out.Cur_Reg.Volt_PI_Pre_Sat.X[PE_MQ],5));
    CHECK(Out.Cur_Reg.Volt_PI_Pre_Sat.X[PE_MQ]==Old.Cur_Reg.Volt_PI_Pre_Sat.X[PE_MQ]);
    CHECK(RTE.Param_Bank.Active_Idx==1 && Param_Active_Get(&Ref)->Ver==1 && RTE.Param_Calib.Applied_Evt==4);
    CHECK(NEAR(Ref.Drive.Ctrl.Cur.Integral.X[PE_MQ],3.2) && NEAR(RTE.Drive.Ctrl.Cur.Integral.X[PE_MQ],2.8));
    CHECK(Param_Active_Get(&RTE)->Gain.Kp.X[PE_MQ]==1.2f && NEAR(Param_Active_Get(&RTE)->Gain.Ki_Ts.X[PE_MQ],0.05));
    CHECK(Param_Calib_Req(&RTE,Req)==PE_APPLIED);
    Struct_Drive_RTE Lower=RTE;
    Struct_Drive_In Changed=Test_Frame(&Lower,5);
    Changed.Drive_Cmd.Target=0.6f;
    CHECK(Test_Step(&Lower,Changed,&Out)==PE_OK);
    Changed.Ver=1;
    CHECK(Test_Step(&Ref,Changed,&Old)==PE_OK);
    CHECK(NEAR(Out.Cur_Reg.Volt_PI_Pre_Sat.X[PE_MQ],4) && NEAR(Old.Cur_Reg.Volt_PI_Pre_Sat.X[PE_MQ],4.2));
    Req.ID++; Req.Base=2; Req.Field_Mask=0x20; Req.Ki.X[PE_MQ]=0;
    CHECK(Param_Calib_Step(&RTE,Req)==PE_READY);
    CHECK(Test_Step(&RTE,Test_Frame(&RTE,5),&Out)==PE_OK && Out.Gate_Req.Ver==2);
    CHECK(NEAR(Out.Cur_Reg.Volt_PI_Pre_Sat.X[PE_MQ],5.2) && NEAR(RTE.Drive.Ctrl.Cur.Integral.X[PE_MQ],2.9));
    CHECK(RTE.Param_Bank.Active_Idx==0 && Param_Active_Get(&RTE)->Ver==3 && RTE.Drive.Param.Ver==3);
    CHECK(Test_Step(&RTE,Test_Frame(&RTE,6),&Out)==PE_OK && Out.Gate_Req.Ver==3);
    CHECK(NEAR(Out.Cur_Reg.Volt_PI_Pre_Sat.X[PE_MQ],5.3) && NEAR(RTE.Drive.Ctrl.Cur.Integral.X[PE_MQ],2.9));
    return 0;
}

/** @brief 同一请求联合调整速度和电流，斜坡限速应通过，限矩和零转矩可行域均须等待。 */
static int Test_Speed_Tune(void)
{
    Struct_Drive_RTE RTE;
    Struct_Drive_Out Out;
    const Struct_Drive_Cfg Cfg=Product_Cfg_Default();
    CHECK(Drive_RTE_Init(&RTE,&Cfg,1,0,1)==PE_OK);
    Struct_Param_Calib Req={.Inst=1,.ID=1,.Base=1,.is_Authorized=true,.e_Action=PE_PI_TUNE,
        .Field_Mask=PE_TUNE_SPD|2,.Spd_Kp=0.06f,.Spd_Ki=2,.Kp={{0,1.25f}}};
    for (uint32_t k=0;k<=19;++k) {
        Struct_Drive_In In=Test_Frame(&RTE,k);
        In.Drive_Cmd.e_Src=PE_SPEED;
        In.Drive_Cmd.Target=120;
        if (k==5) {
            Struct_Drive_RTE Trial=RTE;
            Struct_Param_Calib Bad=Req;
            Bad.Spd_Kp=10;
            CHECK(Param_Calib_Step(&Trial,Bad)==PE_DENIED && Trial.Param_Calib.Reason==PE_TUNE_BAD_VALUE);
            CHECK(Param_Calib_Step(&RTE,Req)==PE_READY);
        }
        if (k==9) for (int i=0;i<2;++i) {
            Struct_Drive_RTE Trial=RTE;
            Struct_Drive_In Limit=In;
            Limit.Drive_Cmd.Trq_Lim=(Struct_Range){0,i ? 0.1f : 0};
            CHECK(Test_Step(&Trial,Limit,&Out)==PE_OK && Out.is_Spd_PI_Limited);
            CHECK(Trial.Param_Calib.e_Status==PE_READY && Trial.Param_Calib.Reason==PE_TUNE_WAIT_LIMIT);
            CHECK(Param_Active_Get(&Trial)->Ver==1 && Param_Active_Get(&Trial)->Gain.Kp.X[PE_MQ]==1);
        }
        CHECK(Test_Step(&RTE,In,&Out)==PE_OK && !Out.Flt);
        if (k>=5 && k<9) CHECK(RTE.Param_Calib.Reason==PE_TUNE_WAIT_SPD && Param_Active_Get(&RTE)->Ver==1);
        if (k==9) {
            CHECK(Out.is_Spd_Ctrl_Called && RTE.Drive.Ctrl.Spd.is_Limited && !Out.is_Spd_PI_Limited);
            CHECK(NEAR(RTE.Drive.Ctrl.Spd.Trq_Cmd,0.5) && NEAR(RTE.Drive.Ctrl.Spd.Integral,-0.09));
            CHECK(Out.Gate_Req.Ver==1 && RTE.Param_Calib.Applied_Evt==9 && Param_Active_Get(&RTE)->Ver==2);
            CHECK(NEAR(RTE.Drive.Ctrl.Cur.Integral.X[PE_MQ],-0.125));
        }
        if (k>9) CHECK(Out.Gate_Req.Ver==2 && Param_Active_Get(&RTE)->Gain.Kp.X[PE_MQ]==1.25f);
        if (k>9 && k<19) CHECK(!Out.is_Spd_Ctrl_Called && NEAR(RTE.Drive.Ctrl.Spd.Integral,-0.09));
    }
    CHECK(Out.is_Spd_Ctrl_Called && NEAR(RTE.Drive.Ctrl.Spd.Trq_Cmd,1.11));
    CHECK(NEAR(RTE.Drive.Ctrl.Spd.Integral,-0.05) && NEAR(Param_Active_Get(&RTE)->Spd_Ki_Ts,0.002));
    return 0;
}

/** @brief 停机同组修改全部字段，再只恢复速度 PI，检查派生值、未选字段及冷建恢复。 */
static int Test_Stopped_Tune(void)
{
    Struct_Drive_RTE RTE;
    Struct_Drive_Out Out;
    const Struct_Drive_Cfg Cfg=Product_Cfg_Default();
    CHECK(Drive_RTE_Init(&RTE,&Cfg,1,0,1)==PE_OK);
    for (uint32_t k=0;k<3;++k) CHECK(Test_Step(&RTE,Test_Frame(&RTE,k),&Out)==PE_OK);
    Struct_Param_Calib Req={.Inst=1,.ID=1,.Base=1,.is_Authorized=true,.e_Action=PE_EDIT,
        .Field_Mask=PE_TUNE_ALL,.Kp={{2,2,3,3}},.Ki={{100,200,300,400}},
        .Spd_Kp=0.075f,.Spd_Ki=2,.Spd_Rate=13000,.Rs=0.33f};
    for (int i=0;i<4;++i) {
        Struct_Drive_RTE Trial=RTE;
        Struct_Param_Calib Bad=Req;
        if (i==0) Bad.Spd_Ki=NAN;
        if (i==1) Bad.Spd_Rate=nextafterf(0,1);
        if (i==2) Bad.Field_Mask|=0x8000;
        if (i==3) Bad.Ki.X[3]=FLT_MAX;
        CHECK(Param_Calib_Step(&Trial,Bad)==PE_DENIED);
        ++Bad.ID;
        Bad.e_Action=PE_APPLY;
        CHECK(Param_Calib_Step(&Trial,Bad)==PE_DENIED && Param_Active_Get(&Trial)->Ver==1);
    }
    for (uint32_t k=3;k<=4;++k) {
        CHECK(Param_Calib_Step(&RTE,Req)==PE_IDLE && Param_Active_Get(&RTE)->Ver==k-2);
        ++Req.ID;
        Req.e_Action=PE_APPLY;
        Req.Field_Mask=0;
        CHECK(Param_Calib_Step(&RTE,Req)==PE_READY);
        Struct_Drive_In In=Test_Frame(&RTE,k);
        In.Drive_Cmd.is_Enb=false;
        CHECK(Test_Step(&RTE,In,&Out)==PE_OK && RTE.Param_Calib.e_Status==PE_APPLIED);
        const Struct_Drive_Param *Param=Param_Active_Get(&RTE);
        CHECK(Param->Ver==k-1 && Param->Mtr.Rs==0.33f && NEAR(Param->Spd_Inc,13));
        CHECK(NEAR(Param->Spd_Ki_Ts,k==3 ? 0.002 : 0.001));
        CHECK(NEAR(Param->Cfg.Spd_Kp,k==3 ? 0.075 : 0.05));
        for (int i=0;i<4;++i) {
            CHECK(NEAR(Param->Gain.Ki_Ts.X[i],0.01*(i+1)));
            CHECK(Param->Gain.Kp.X[i]==(i<2 ? 2 : 3));
        }
        ++Req.ID;
        ++Req.Base;
        Req.e_Action=PE_DEFAULTS;
        Req.Field_Mask=PE_TUNE_SPD;
    }
    CHECK(Drive_RTE_Init(&RTE,&Cfg,1,0,1)==PE_OK);
    CHECK(!RTE.Param_Bank.Active_Idx && !RTE.Param_Calib.ID && Param_Active_Get(&RTE)->Ver==1);
    CHECK(Param_Active_Get(&RTE)->Mtr.Rs==0.1f && RTE.Param_Bank.Param[1].Cfg.Spd_Rate==10000);
    return 0;
}

/** @brief 检查标定动作、权限和版本的拒绝条件。 */
static int Test_Param_Calib_Edges(void)
{
    Struct_Drive_RTE RTE={0};
    Struct_Drive_Out Out;
    Struct_Drive_Cfg Cfg=Product_Cfg_Default();
    Struct_Param_Calib Edit={1,2,1,true,PE_EDIT,0.25f,{{1,1,2,2}},0};
    CHECK(Param_Calib_Req(NULL,Edit)==PE_DENIED && Param_Calib_Req(&RTE,Edit)==PE_DENIED);
    CHECK(Drive_RTE_Init(&RTE,&Cfg,1,0,1)==PE_OK);
    for (uint32_t k=0;k<3;++k) CHECK(Test_Step(&RTE,Test_Frame(&RTE,k),&Out)==PE_OK);
    for (int i=0;i<PE_AXES;++i) {
        Struct_Drive_RTE RTE_X=RTE;
        Struct_Param_Calib Bad=Edit;
        Bad.Kp.X[i]=-1;
        CHECK(Param_Calib_Step(&RTE_X,Bad)==PE_DENIED && Param_Active_Get(&RTE_X)->Ver==1);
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
            CHECK(Param_Calib_Idle_Step(&RTE_X)==PE_DENIED && Param_Active_Get(&RTE_X)->Ver==1);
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
        CHECK(RTE_X.Param_Calib.e_Status==PE_DENIED && Param_Active_Get(&RTE_X)->Ver==1);
        if (i==5) CHECK(RTE_X.Calls==3 && Out.Flt==PE_F_TRIP);
        if (i==6) {
            Struct_Param_Calib Retry=Apply;
            ++Retry.ID;
            CHECK(Param_Calib_Step(&RTE_X,Retry)==PE_DENIED && RTE_X.Param_Calib.ID==Retry.ID);
        }
    }
    return 0;
}

/** @brief 对照草稿、候选与活动参数，核实版本末值和入口故障阻止发布时旧组仍可辨认。 */
int Test_Param_Calib(void)
{
    Struct_Drive_Cfg Cfg = Product_Cfg_Default();
    Struct_Drive_RTE RTE;
    Struct_Drive_Out Out;
    Cfg.e_Mtr = MTR_DTPPMSM_01;
    CHECK(Drive_RTE_Init(&RTE,&Cfg,1,0,1)==PE_OK);
    for (uint32_t k=0;k<3;++k) CHECK(Test_Step(&RTE,Test_Frame(&RTE,k),&Out)==PE_OK);
    Struct_Param_Calib Param_Calib = {1,1,1,true,PE_EDIT,0.3f,{{2,2,2,2}},0};
    CHECK(Param_Calib_Step(&RTE,Param_Calib)==PE_IDLE && Param_Active_Get(&RTE)->Mtr.Rs==0.1f);
    Param_Calib.ID++; Param_Calib.e_Action=PE_APPLY;
    CHECK(Param_Calib_Step(&RTE,Param_Calib)==PE_READY && Param_Active_Get(&RTE)->Ver==1);
    Struct_Drive_RTE Interrupted = RTE;
    Struct_Drive_In In = Test_Frame(&RTE,3); In.Drive_Cmd.is_Enb=false;
    Struct_Drive_RTE Staged = RTE;
    Struct_Drive_In Prepared;
    const Struct_Window_State Window = PC_Window_Build(&In);
    CHECK(Drive_RTE_Begin(&Staged,&In,&Window,&Out,&Prepared)==PE_OK && Prepared.Ver==2);
    CHECK(Drive_Ctrl_Step(&Staged.Drive,Param_Active_Get(&Staged),&Prepared,Staged.is_Spd_Due,&Out)==PE_OK);
    CHECK(Drive_RTE_Finish(&Staged,&Prepared,&Window,&Out,PE_OK)==PE_OK && Out.Gate_Req.Ver==2);
    CHECK(Drive_RTE_Step(&RTE,&In,&Window,&Out)==PE_OK && RTE.Param_Calib.e_Status==PE_APPLIED && Param_Active_Get(&RTE)->Ver==2);
    CHECK(In.Ver==1 && !Out.Flt && RTE.Calls==Staged.Calls);
    CHECK(RTE.Param_Calib.Applied_Evt==3 && Param_Active_Get(&RTE)->Mtr.Rs==0.3f && Out.Gate_Req.Ver==2);
    CHECK(Param_Calib_Step(&RTE,Param_Calib)==PE_APPLIED && Param_Active_Get(&RTE)->Ver==2);
    CHECK(Staged.Param_Calib.Applied_Evt==3 && Param_Active_Get(&Staged)->Mtr.Rs==0.3f);
    CHECK(Param_Active_Get(&Staged)->Gain.Kp.X[0]==2 && Staged.Cnt==RTE.Cnt);
    Struct_Drive_RTE Scratch = RTE;
    Struct_Param_Calib Edit = {.Inst=1,.ID=3,.Base=2,.is_Authorized=true,.e_Action=PE_DEFAULTS};
    CHECK(Param_Calib_Step(&Scratch,Edit)==PE_IDLE && Scratch.Param_Bank.Param[Scratch.Param_Bank.Active_Idx ^ 1U].Mtr.Rs==0.1f);
    CHECK(Scratch.Param_Bank.Param[Scratch.Param_Bank.Active_Idx ^ 1U].Gain.Kp.X[0]==1 && Param_Active_Get(&Scratch)->Gain.Kp.X[0]==2);
    Edit.ID++; Edit.e_Action=PE_DISCARD;
    CHECK(Param_Calib_Step(&Scratch,Edit)==PE_IDLE && Scratch.Param_Bank.Param[Scratch.Param_Bank.Active_Idx ^ 1U].Mtr.Rs==0.3f);
    Edit.ID++; Edit.e_Action=PE_SAVE;
    CHECK(Param_Calib_Step(&Scratch,Edit)==PE_UNSUPPORTED && Param_Active_Get(&Scratch)->Ver==2);
    for (int i=0;i<3;++i) {
        Edit.ID++; Edit.e_Action=PE_EDIT;
        Edit.Rs=i==0 ? 0 : (i==1 ? -1 : NAN);
        CHECK(Param_Calib_Step(&Scratch,Edit)==PE_DENIED);
        Edit.ID++; Edit.e_Action=PE_APPLY;
        CHECK(Param_Calib_Step(&Scratch,Edit)==PE_DENIED && Param_Active_Get(&Scratch)->Ver==2);
    }
    /* 独立初始化的末版夹具，进入事务前已绑定，无拍中写入。 */
    Struct_Drive_RTE Last;
    CHECK(Drive_RTE_Init(&Last,&Cfg,1,0,1)==PE_OK);
    CHECK(ASW_Param_Build(&Cfg,UINT32_MAX,&Last.Param_Bank.Param[0]));
    CHECK(Drive_Ctrl_Init(&Last.Drive,1,Param_Active_Get(&Last))==PE_OK);
    for (uint32_t k=0;k<3;++k) CHECK(Test_Step(&Last,Test_Frame(&Last,k),&Out)==PE_OK);
    Edit.Base=UINT32_MAX; Edit.ID++; Edit.e_Action=PE_DISCARD;
    CHECK(Param_Calib_Step(&Last,Edit)==PE_IDLE);
    Edit.ID++; Edit.e_Action=PE_APPLY;
    CHECK(Param_Calib_Step(&Last,Edit)==PE_DENIED && Param_Active_Get(&Last)->Ver==UINT32_MAX);
    Edit.ID++; Edit.e_Action=PE_SPEED_RATE; Edit.Spd_Rate=5000;
    CHECK(Param_Calib_Step(&Last,Edit)==PE_DENIED && Param_Active_Get(&Last)->Ver==UINT32_MAX);
    In.Trip_Bridge_Mask = 1;
    CHECK(Test_Step(&Interrupted,In,&Out)==PE_OK && Interrupted.Param_Calib.e_Status==PE_DENIED);
    CHECK(Param_Active_Get(&Interrupted)->Ver==1 && Param_Active_Get(&Interrupted)->Mtr.Rs==0.1f);
    /* 同一机型标定后再经历跳闸和授权复位，保留首因及已经采用的版本。 */
    for (uint32_t k=4;k<=11;++k) {
        In=Test_Frame(&RTE,k);
        In.Drive_Cmd.is_Enb=k==7;
        In.Trip_Bridge_Mask=k==7 ? 2 : 0;
        In.Drive_Cmd.is_Rst=In.is_Rst_Authorized=k==9;
        CHECK(Test_Step(&RTE,In,&Out)==PE_OK);
        CHECK(Param_Active_Get(&RTE)->Cfg.e_Mtr==MTR_DTPPMSM_01 && RTE.Drive.Param.e_Mtr==MTR_DTPPMSM_01);
    }
    CHECK(RTE.Drive.e_Mode==PE_STANDBY && RTE.Drive.Trip_Bridge_Mask==2 && RTE.is_Acquired);
    CHECK(RTE.Drive.First_Evt==7 && RTE.Drive.First_Cause==PE_F_TRIP);
    CHECK(Param_Active_Get(&RTE)->Ver==2 && Param_Active_Get(&RTE)->Mtr.Rs==0.3f && Drive_Ctrl_Param_Matches(&RTE.Drive,Param_Active_Get(&RTE)));
    CHECK(!Test_Param_Calib_Edges() && !Test_Stopped_Tune());
#if PE_CCS_TUNE
    CHECK(!Test_CCS_Tune());
#endif
    CHECK(!Test_PI_Migration() && !Test_Current_Tune() && !Test_Speed_Tune());
    return 0;
}

/** @brief 跨拍保持排队请求，在采用事件同时核对活动版、派生版、参数许可和回执时标。 */
int Test_Publication(void)
{
    Struct_Drive_Cfg Cfg = Product_Cfg_Default();
    Cfg.e_Mtr = MTR_DTPPMSM_02;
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
    CHECK(Param_Calib_Step(&RTE,Param_Calib)==PE_DENIED && Drive_Ctrl_Param_Matches(&RTE.Drive,Param_Active_Get(&RTE)));
    Param_Calib.ID++; Param_Calib.e_Action=PE_EDIT; Param_Calib.Kp.X[3]=2;
    CHECK(Param_Calib_Req(&RTE,Param_Calib)==PE_QUEUED);
    Param_Calib.Kp.X[3]=9;
    Param_Calib.ID++;
    CHECK(Param_Calib_Req(&RTE,Param_Calib)==PE_DENIED);
    for (uint32_t k=3; k<6; ++k) {
        CHECK(Test_Step(&RTE,PC_Frame_Build(&RTE,k,k*100,Test_Bus,3),&Out)==PE_OK && Out.e_Mode==PE_STANDBY);
        CHECK(Param_Active_Get(&RTE)->Ver==1 && RTE.Calls==k+1 && RTE.Param_Calib.e_Status==PE_QUEUED);
    }
    CHECK(Param_Calib_Idle_Step(&RTE)==PE_IDLE && RTE.Param_Bank.Param[RTE.Param_Bank.Active_Idx ^ 1U].Gain.Kp.X[3]==2);
    Param_Calib.e_Action=PE_APPLY;
    CHECK(Param_Calib_Step(&RTE,Param_Calib)==PE_READY && Param_Active_Get(&RTE)->Ver==1 && RTE.Drive.Param.Ver==1);
    CHECK(RTE.Param_Bank.Param[RTE.Param_Bank.Active_Idx ^ 1U].Ver==2 && RTE.Param_Bank.Param[RTE.Param_Bank.Active_Idx ^ 1U].Derived_Ver==2);
    CHECK(Param_Calib_Req(&RTE,Param_Calib)==PE_READY);
    Struct_Param_Calib Conflict=Param_Calib;
    Conflict.e_Action=PE_DISCARD;
    CHECK(Param_Calib_Req(&RTE,Conflict)==PE_DENIED);
    --Conflict.ID;
    CHECK(Param_Calib_Req(&RTE,Conflict)==PE_DENIED);
    CHECK(RTE.Param_Bank.Param[RTE.Param_Bank.Active_Idx ^ 1U].Cfg.e_Mtr==Cfg.e_Mtr && RTE.Param_Bank.Param[RTE.Param_Bank.Active_Idx ^ 1U].Cfg.Kp.X[3]==2);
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
        CHECK(Param_Active_Get(&RTE_B)->Ver==1 && Drive_Ctrl_Param_Matches(&RTE_B.Drive,Param_Active_Get(&RTE_B)) && RTE_B.PWM.is_Inhibit_Cmd);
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
    CHECK(Param_Active_Get(&RTE)->Mtr.Rs==0.3f && Param_Active_Get(&RTE)->Gain.Kp.X[3]==2 && Out.Gate_Req.Ver==2);
    CHECK(RTE.Param_Calib.Applied_Evt==6 && RTE.Drive.Param.Ver==2 && Param_Active_Get(&RTE)->Derived_Ver==2);
    CHECK(Param_Active_Get(&RTE)->Cfg.e_Mtr==MTR_DTPPMSM_02 && RTE.Drive.Param.e_Mtr==MTR_DTPPMSM_02);
    CHECK(Param_Active_Get(&RTE)->Mtr.Np==5 && fabs(Param_Active_Get(&RTE)->Omega_Elec_Scale-0.52359877560)<1e-7);
    /* 恢复默认时按已绑定的 02 号记录取电阻，草稿不能提前改变活动组。 */
    ++Param_Calib.ID;
    Param_Calib.Base=2;
    Param_Calib.e_Action=PE_DEFAULTS;
    CHECK(Param_Calib_Step(&RTE,Param_Calib)==PE_IDLE && Param_Active_Get(&RTE)->Mtr.Rs==0.3f);
    CHECK(RTE.Param_Bank.Param[RTE.Param_Bank.Active_Idx ^ 1U].Mtr.Rs==0.2f && RTE.Param_Bank.Param[RTE.Param_Bank.Active_Idx ^ 1U].Cfg.e_Mtr==MTR_DTPPMSM_02);
    return 0;
}

/** @brief 在速度任务之间申请收紧斜率，区分准入前故障拒绝与采用后撤权保留新版。 */
int Test_Rate_Update(void)
{
    Struct_Drive_Cfg Cfg = Product_Cfg_Default();
    Cfg.e_Mtr = MTR_DTPPMSM_01;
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
        CHECK(Param_Calib_Step(&Test,Trial)==PE_DENIED && Param_Active_Get(&Test)->Ver==1);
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
    CHECK(Param_Calib_Idle_Step(&RTE)==PE_READY && Param_Active_Get(&RTE)->Ver==1);
    Struct_Drive_RTE Pre = RTE, After = RTE;
    Struct_Drive_In In = Test_Frame(&RTE,9);
    In.Drive_Cmd.e_Src = PE_SPEED;
    In.Drive_Cmd.Target = 120;
    Struct_Window_State Window = PC_Window_Build(&In);
    Window.Flt = PE_F_TRIP;
    CHECK(Drive_RTE_Step(&Pre,&In,&Window,&Out)==PE_OK && Out.Flt==PE_F_TRIP);
    CHECK(Pre.Param_Calib.e_Status==PE_DENIED && Param_Active_Get(&Pre)->Ver==1 && !Out.Gate_Req.is_Valid);
    Window.Flt = 0; Window.PWM_Available_Mask = 0;
    CHECK(Drive_RTE_Step(&After,&In,&Window,&Out)==PE_OK && !Out.Flt);
    CHECK(Param_Active_Get(&After)->Ver==2 && After.Param_Calib.e_Status==PE_APPLIED && After.PWM.is_Inhibit_Cmd);
    Drive_RTE_Inhibit(&After,&Out,PE_F_TRIP,9);
    CHECK(Param_Active_Get(&After)->Ver==2 && After.Param_Calib.e_Status==PE_APPLIED && After.PWM.is_Inhibit_Cmd);
    CHECK(Out.Flt==PE_F_TRIP && Out.e_Mode==PE_FAILURE);
    CHECK(Out.is_Spd_Ctrl_Called && Out.Cur_Cmd.is_Valid &&
          !After.Drive.Ctrl.Spd.is_Valid && !After.Drive.Ctrl.is_Cur_Cmd_Published);
    CHECK(Test_Step(&RTE,In,&Out)==PE_OK && Out.is_Spd_Ctrl_Called && Out.Cur_Cmd.Origin==9);
    CHECK(RTE.Param_Calib.Applied_Evt==9 && Out.Cur_Cmd.Ver==2 && Out.Gate_Req.Ver==2);
    CHECK(NEAR(RTE.Drive.Ctrl.Spd.Spd_Ramp,5) && RTE.Calls==10 && Param_Active_Get(&RTE)->Gain.Kp.X[0]==1);
    CHECK(Param_Active_Get(&RTE)->Mtr.Rs==0.1f && Param_Active_Get(&RTE)->Cfg.Spd_Rate==5000);
    CHECK(Param_Active_Get(&RTE)->Spd_Inc==5000*Param_Active_Get(&RTE)->Spd_Ts);
    CHECK(Param_Active_Get(&RTE)->Cfg.e_Mtr==MTR_DTPPMSM_01 && RTE.Drive.Param.e_Mtr==MTR_DTPPMSM_01);
    CHECK(Param_Active_Get(&RTE)->Mtr.Np==4 && fabs(Param_Active_Get(&RTE)->Omega_Elec_Scale-0.41887902048)<1e-7);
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
        CHECK(Param_Active_Get(&Wait)->Ver==1 && !Out.is_Spd_Ctrl_Called);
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
