/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file Test_Drive_Snapshot.c
 * @brief 整机快照、反馈资格及多实例隔离测试。
 *
 * @note 无参 int 检查函数以 0 表示通过，非零表示失败。
 */

#include "Test_Drive_Internal.h"
#include <float.h>

/* 用有效旧请求和非零诊断预填输出，检查各独立入口和提前返回。 */
static const Struct_Drive_Out Stale = {
    .Gate_Req = {.e_Gate=PE_GATE_PWM, .is_Valid=true, .is_Permit=true, .Duty={{1,2,3,4,5,6}}},
    .Cur_Cmd = {.is_Valid=true, .Evt=99}, .is_Cur_Ctrl_Called=true, .is_Spd_Ctrl_Called=true,
    .Flt=PE_F_BUS, .is_Ctrl_Limited=true, .PWM_Mod.Span_Lim_Mask=3
};

/**
 * @brief 判断输出中待检查的字段是否已清空。
 *
 * @param[in]  Out  本拍模式、控制结果、执行请求与故障记录
 *
 * @return 所检查字段均已复位时为 true。
 */
static bool Test_Cleared(const Struct_Drive_Out *Out)
{
    for (int i=0; i<6; ++i) if (Out->Gate_Req.Duty.X[i]!=0) return false;
    return !Out->Gate_Req.is_Valid && !Out->Gate_Req.is_Permit && Out->Gate_Req.e_Gate==PE_GATE_OFF &&
           !Out->Cur_Cmd.is_Valid && !Out->Cur_Cmd.Evt && !Out->is_Cur_Ctrl_Called && !Out->is_Spd_Ctrl_Called &&
           !Out->is_Ctrl_Limited && !Out->PWM_Mod.Span_Lim_Mask;
}

/** @brief 预填非零请求与诊断量，检查提前返回后应清的输出以及仅禁止 PWM 时仍保留的积分。 */
int Test_Snapshot(void)
{
    Struct_Drive_RTE RTE;
    Struct_Drive_Out Out = Stale;
    const Struct_Drive_Cfg Cfg = Product_Cfg_Default();
    CHECK(Drive_RTE_Init(&RTE,&Cfg,1,0,1)==PE_OK);
    Struct_Drive_In In = Test_Frame(&RTE,0), Prepared = {.Evt=77};
    Struct_Window_State Window = PC_Window_Build(&In);
    In.is_Present = false;
    CHECK(Drive_RTE_Begin(&RTE,&In,&Window,&Out,&Prepared)==PE_WAIT);
    CHECK(Out.is_Waiting && Test_Cleared(&Out) && !Out.Flt && Prepared.Evt==77 && !RTE.Calls);
    Out = Stale;
    CHECK(Drive_Ctrl_Step(&RTE.Drive,Param_Active_Get(&RTE),NULL,false,&Out)==PE_INVALID && Test_Cleared(&Out) && !Out.Flt);
    CHECK(!Test_Startup(&RTE,&Out,1));
    Out = Stale;
    CHECK(Test_Step(&RTE,Test_Frame(&RTE,3),&Out)==PE_DUPLICATE && Test_Cleared(&Out) && !Out.Flt && RTE.Calls==4);
    In = Test_Frame(&RTE,4);
    Window = PC_Window_Build(&In);
    Struct_Drive_RTE Bad = RTE;
    Out = Stale;
    CHECK(Drive_RTE_Begin(&Bad,&In,&Window,&Out,NULL)==PE_INVALID &&
          Test_Cleared(&Out) && !Out.Flt && Bad.PWM.is_Inhibit_Cmd);
    Bad = RTE;
    CHECK(Drive_RTE_Step(&Bad,&In,&Window,NULL)==PE_INVALID && !Bad.Drive.Flt_Latched);
    CHECK(!Bad.Drive.First_Cause && Bad.PWM.is_Inhibit_Cmd);
    Bad = RTE;
    In.is_Rst_Authorized = true;
    Window.Flt = PE_F_TRIP;
    CHECK(Drive_RTE_Begin(&Bad,&In,&Window,&Out,&Prepared)==PE_OK && !Prepared.is_Rst_Authorized);
    CHECK(In.is_Rst_Authorized && Bad.Drive.Flt_Latched==PE_F_TRIP);
    Struct_Drive_RTE No_Ramp=RTE;
    No_Ramp.Drive.Ctrl.is_Cur_Cmd_Published=false;
    No_Ramp.Drive.Ctrl.Spd.Trq_Ramp=2;
    Struct_Drive_In Off=Test_Frame(&No_Ramp,4);
    Off.Drive_Cmd.is_Enb=false;
    CHECK(Test_Step(&No_Ramp,Off,&Out)==PE_OK && !Out.Flt && Out.e_Mode==PE_STANDBY);
    CHECK(!No_Ramp.Drive.Ctrl.Spd.Trq_Ramp && !Out.Gate_Req.is_Permit && !Out.is_Cur_Ctrl_Called);
    Bad = RTE;
    CHECK(Drive_RTE_Step(&Bad,&In,&Window,&Out)==PE_OK && In.is_Rst_Authorized);
    CHECK(Out.Flt==PE_F_TRIP && !Out.Gate_Req.is_Valid);
    Bad = RTE;
    Window.Flt = 0;
    In.Ver++;
    CHECK(Drive_RTE_Begin(&Bad,&In,&Window,&Out,&Prepared)==PE_OK && Prepared.Ver==In.Ver);
    CHECK(Bad.Drive.Flt_Latched==PE_F_FRAME && !Prepared.is_Rst_Authorized);
    In = Test_Frame(&RTE,4);
    Out = Stale;
    Window.PWM_Available_Mask = 0;
    CHECK(Drive_RTE_Begin(&RTE,&In,&Window,&Out,&Prepared)==PE_OK && Test_Cleared(&Out) && !Out.Flt);
    In.Drive_Cmd.Target = 0;
    CHECK(Prepared.Drive_Cmd.Target==1.2f && Prepared.Evt==4);
    Out = Stale;
    CHECK(Drive_Ctrl_Step(&RTE.Drive,Param_Active_Get(&RTE),&Prepared,RTE.is_Spd_Due,&Out)==PE_OK);
    CHECK(!Out.Flt && Out.Gate_Req.is_Valid && Out.is_Cur_Ctrl_Called && !Out.is_Spd_Ctrl_Called);
    CHECK(NEAR(Out.Cur_Cmd.Point.Cur.X[1],2));
    CHECK(Drive_RTE_Finish(&RTE,&Prepared,&Window,&Out,PE_OK)==PE_OK);
    CHECK(Out.e_Mode==PE_RUN && !Out.Flt && RTE.PWM.is_Inhibit_Cmd);
    CHECK(Out.Gate_Req.is_Valid && Out.Gate_Req.Evt==4 && !RTE.Drive.First_Cause);
    for (int i=0; i<PE_AXES; ++i) CHECK(RTE.Drive.Ctrl.Cur.Integral.X[i]==Out.Cur_Reg.Integral_Cand.X[i]);
    /* 本拍仅禁止普通 PWM，已提交的积分保留。 */
    CHECK(Test_Step(&RTE,Test_Frame(&RTE,5),&Out)==PE_OK && Out.Gate_Req.is_Valid && !RTE.PWM.is_Inhibit_Cmd);
    CHECK(NEAR(Out.Cur_Reg.Volt_Cmd.X[1],2.2));
    Struct_Spd_State Spd_State = {0};
    Struct_Motion Motion = {.is_Spd_Ready=true};
    Out = Stale;
    In.Drive_Cmd.e_Src = PE_DIRECT;
    In.Drive_Cmd.is_Direct_Authorized = true;
    In.Drive_Cmd.Direct = (Struct_Dq){0,2};
    In.Drive_Cmd.Trq_Lim = (Struct_Range){-1,1};
    CHECK(Cur_Cmd_Step(Param_Active_Get(&RTE),&In,Motion,&Spd_State,&Out.Cur_Cmd));
    CHECK(Out.Cur_Cmd.is_Valid && Out.Cur_Cmd.Evt==In.Evt && Out.Cur_Cmd.Point.is_Derated);
    CHECK(NEAR(Out.Cur_Cmd.Point.Trq_Est,1) && NEAR(Out.Cur_Cmd.Point.Cur.X[PE_MQ],5.0/3));
    CHECK(Param_Active_Get(&RTE)->Cfg.Cur_Cmd_Cfg.Trq_Lim.High==Cfg.Cur_Cmd_Cfg.Trq_Lim.High);
    In = Test_Frame(&RTE,6);
    In.Drive_Cmd.is_Enb = false;
    CHECK(Test_Step(&RTE,In,&Out)==PE_OK && !Out.Flt && Out.e_Mode==PE_STANDBY);
    CHECK(!Out.is_Cur_Ctrl_Called && !Out.Cur_Cmd.is_Valid &&
          !RTE.Drive.Ctrl.Cur.is_Fbk_Pre_Valid && RTE.PWM.is_Inhibit_Cmd);
    for (int i=0;i<PE_AXES;++i) CHECK(RTE.Drive.Ctrl.Cur.Integral.X[i]==0);
    CHECK(Out.Gate_Req.e_Gate==PE_GATE_OFF && !Out.Gate_Req.is_Permit && !Out.Gate_Req.is_Valid);
    return 0;
}

/**
 * @brief 对照独立运行结果，验证另一实例故障复位及按不同机型冷启动时的隔离。
 *
 * A 先经历故障复位，再分别以 02、01 冷启动。B 的分频、四轴提交和 PWM 不受影响。
 */
int Test_Isolation(void)
{
    Struct_Drive_Cfg Cfg = Product_Cfg_Default();
    Struct_Drive_RTE RTE_A, RTE_B, Solo;
    Struct_Drive_Out Out_X, Out_Y, Expected;
    Cfg.e_Mtr=MTR_DTPPMSM_01;
    CHECK(Drive_RTE_Init(&RTE_A,&Cfg,11,0,1)==PE_OK);
    CHECK(Drive_RTE_Init(&RTE_B,&Cfg,22,0,1)==PE_OK);
    Solo = RTE_B;
    const uint32_t Start_02=12, Restart_01=18;
    for (uint32_t k=0; k<=Restart_01+4; ++k) {
        /* 前一拍已停止 A。复用其存储区，B 的调度和实参保持连续。 */
        if (k==Start_02 || k==Restart_01) {
            CHECK(RTE_A.PWM.is_Inhibit_Cmd && !RTE_A.Drive.Flt_Latched);
            Cfg.e_Mtr=k==Start_02 ? MTR_DTPPMSM_02 : MTR_DTPPMSM_01;
            CHECK(Drive_RTE_Init(&RTE_A,&Cfg,11,k*100U,1)==PE_OK);
            CHECK(!RTE_A.is_Acquired && !RTE_A.Calls && !RTE_A.Cnt && Param_Active_Get(&RTE_A)->Ver==1);
            CHECK(!RTE_A.Drive.First_Cause && !RTE_A.Drive.Motion.is_Pos_Seen && !RTE_A.Param_Calib.ID);
            for (int i=0;i<PE_AXES;++i) CHECK(RTE_A.Drive.Ctrl.Cur.Integral.X[i]==0);
        }
        Struct_Drive_In Cur_A = Test_Frame(&RTE_A,k), Cur_B = Test_Frame(&RTE_B,k);
        const uint32_t Local=k-(k>=Restart_01 ? Restart_01 : k>=Start_02 ? Start_02 : 0U);
        if (k==Start_02-1 || k==Restart_01-1) Cur_A.Drive_Cmd.is_Enb=false;
        else if (k>=Start_02) Cur_A.Drive_Cmd.is_Enb=Local>=3;
        Cur_B.Drive_Cmd.e_Src = PE_SPEED;
        Cur_B.Drive_Cmd.Target = 10;
        if (k==4) Cur_A.Trip_Bridge_Mask = 1;
        if (k>=5 && k<=8) {
            Cur_A.Drive_Cmd.is_Enb = false;
            Cur_A.is_Rst_Authorized = true;
            Cur_A.Drive_Cmd.is_Rst = k==7;
        }
        Out_X = Out_Y = Stale;
        CHECK(Test_Step(&Solo,Cur_B,&Expected)==PE_OK);
        CHECK(Test_Step(&RTE_A,Cur_A,&Out_X)==PE_OK && Test_Step(&RTE_B,Cur_B,&Out_Y)==PE_OK);
        if (k==4) CHECK(Out_X.Flt==PE_F_TRIP && !Out_X.Gate_Req.is_Valid);
        if (k==7) CHECK(Out_X.e_Mode==PE_INIT && !RTE_A.Drive.Flt_Latched && RTE_A.Drive.First_Cause==PE_F_TRIP);
        CHECK(Param_Active_Get(&RTE_A)->Cfg.e_Mtr==Cfg.e_Mtr && RTE_A.Drive.Param.e_Mtr==Cfg.e_Mtr);
        CHECK(Param_Active_Get(&RTE_A)->Mtr.Np==(k>=Start_02 && k<Restart_01 ? 5 : 4));
        if (k>=Start_02) {
            /* 第 3 拍使能只建立反馈资格，第 4 拍首次调节并发出请求。 */
            CHECK(!Out_X.Flt && Out_X.Gate_Req.is_Valid==(Local==4));
            CHECK(Out_X.is_Cur_Ctrl_Called==(Local==4));
            if (Local==3) CHECK(Out_X.e_Mode==PE_RUN && RTE_A.Drive.Ctrl.Cur.is_Fbk_Pre_Valid);
        }
        CHECK(Param_Active_Get(&RTE_B)->Cfg.e_Mtr==MTR_DTPPMSM_01 && Param_Active_Get(&RTE_B)->Mtr.Np==4);
        CHECK(!Out_Y.Flt && !RTE_B.Drive.First_Cause && Out_Y.Gate_Req.Inst==22 && Out_X.Gate_Req.Inst==11);
        CHECK(Out_Y.is_Spd_Ctrl_Called==(k==9 || k==19) && Out_Y.Gate_Req.is_Valid==(k>=9));
        if (Out_Y.is_Spd_Ctrl_Called) CHECK(Out_Y.Cur_Cmd.Origin==k &&
            Out_Y.Cur_Cmd.Trq_Read==RTE_B.Drive.Ctrl.Spd.Trq_Cmd);
        CHECK(!memcmp(RTE_B.PWM.Cmp,Solo.PWM.Cmp,sizeof RTE_B.PWM.Cmp));
        CHECK(RTE_B.Calls==k+1 && RTE_B.Cnt==Solo.Cnt && RTE_B.PWM.is_Inhibit_Cmd==Solo.PWM.is_Inhibit_Cmd);
        for (int i=0; i<6; ++i) CHECK(Out_Y.Gate_Req.Duty.X[i]==Expected.Gate_Req.Duty.X[i]);
        for (int i=0; i<PE_AXES; ++i)
            CHECK(RTE_B.Drive.Ctrl.Cur.Integral.X[i]==Solo.Drive.Ctrl.Cur.Integral.X[i]);
    }
    return 0;
}

/**
 * @brief 检查产品配置边界和无效组合。
 *
 * 每次从同一有效组出发，失败时保留原先发布的派生组。
 */
static int Test_Cfg_Edge(void)
{
    Struct_Drive_Cfg Cfg=Product_Cfg_Default();
    Struct_Drive_Param Active;
    Struct_Drive_RTE RTE;
    const Enum_Mtr_ID IDs[]={MTR_DTPPMSM_01,MTR_DTPPMSM_02,MTR_DTPPMSM_01};
    const double L[2][4]={{0.002,0.002,0.001,0.001},{0.0025,0.004,0.0015,0.002}};
    for (int i=0;i<3;++i) {
        const int j=i%2;
        Cfg.e_Mtr=IDs[i];
        CHECK(Drive_RTE_Init(&RTE,&Cfg,1,0,1)==PE_OK);
        const Struct_Drive_Param *Groups[]={Param_Active_Get(&RTE),&RTE.Param_Bank.Param[RTE.Param_Bank.Active_Idx ^ 1U]};
        for (int g=0;g<2;++g) {
            const Struct_Drive_Param *P=Groups[g];
            CHECK(P->Cfg.e_Mtr==IDs[i] && P->Mtr.Np==4U+(unsigned)j && P->Mtr.Rs==(j ? 0.2f : 0.1f));
            CHECK(P->Ver==1 && P->Derived_Ver==1 && NEAR(P->Base.Trq_Factor_Zero_Dx,0.6));
            CHECK(fabs(P->Omega_Elec_Scale-(4+j)*6.283185307179586/60)<1e-7);
            for (int a=0;a<PE_AXES;++a) CHECK(NEAR(P->Mtr.Inductance.X[a],L[j][a]));
        }
        CHECK(RTE.Drive.Param.e_Mtr==IDs[i] && Drive_Ctrl_Param_Matches(&RTE.Drive,Param_Active_Get(&RTE)));
        CHECK(RTE.PWM.is_Inhibit_Cmd && !RTE.is_Acquired && RTE.Drive.e_Mode==PE_SLEEP);
    }
    for (int i=0;i<2;++i) {
        Cfg.e_Mtr=i ? (Enum_Mtr_ID)99 : MTR_NONE;
        CHECK(Drive_RTE_Init(&RTE,&Cfg,1,0,1)==PE_INVALID);
        CHECK(!RTE.is_Init && RTE.PWM.is_Inhibit_Cmd && RTE.Drive.Flt_Latched==PE_F_CONFIG);
        CHECK(!RTE.Drive.Param.is_Valid);
    }
    Cfg.e_Mtr=MTR_DTPPMSM_01;
    CHECK(ASW_Param_Build(&Cfg,7,&Active));
    /* 同一 3 A 边界下，02 的零点合格，+3 A 端点仅 0.5325 N·m/A。 */
    Struct_Drive_Cfg Limit=Cfg;
    Limit.Cur_Cmd_Cfg.Trq_Factor_Min=0.55f;
    CHECK(Drive_RTE_Init(&RTE,&Limit,1,0,1)==PE_OK);
    Limit.e_Mtr=MTR_DTPPMSM_02;
    CHECK(!ASW_Param_Build(&Limit,8,&Active) && Active.Ver==7 && Active.Cfg.e_Mtr==MTR_DTPPMSM_01);
    CHECK(Active.Mtr.Np==4 && Active.Derived_Ver==7 && fabs(Active.Omega_Elec_Scale-0.41887902048)<1e-7);
    CHECK(Drive_RTE_Init(&RTE,&Limit,1,0,1)==PE_INVALID && RTE.PWM.is_Inhibit_Cmd);
    CHECK(!RTE.is_Init && !RTE.Drive.Param.is_Valid && RTE.Drive.Flt_Latched==PE_F_CONFIG);
    /* 独立转矩入口只核零点，排除直给端点影响。02 恰等于下限，01 高一个单精度间隔。 */
    const float Lower=0.5999999642372131f;
    for (int i=0;i<2;++i) {
        Struct_Mtr Mtr;
        Struct_Cur_Point Point;
        CHECK(Mtr_Param_Convert(Mtr_Param_Find(IDs[i]),&Mtr));
        Limit.Cur_Cmd_Cfg.Trq_Factor_Min=nextafterf(Lower,0);
        CHECK(Cur_Cmd_Gen_Range_Step(&Mtr,&Limit.Cur_Cmd_Cfg,Limit.Cur_Cmd_Cfg.Trq_Lim,
                                     Limit.Bridge,0,0,1,NULL,&Point));
        CHECK(Point.Trq_Factor==(i ? Lower : nextafterf(Lower,1)));
        Limit.Cur_Cmd_Cfg.Trq_Factor_Min=Lower;
        CHECK(Cur_Cmd_Gen_Range_Step(&Mtr,&Limit.Cur_Cmd_Cfg,Limit.Cur_Cmd_Cfg.Trq_Lim,
                                     Limit.Bridge,0,0,1,NULL,&Point)==(i==0));
    }
    CHECK(!ASW_Param_Build(NULL,8,&Active) && !ASW_Param_Build(&Cfg,8,NULL));
    CHECK(!ASW_Param_Build(&Cfg,0,&Active) && Active.Ver==7);
    CHECK(Drive_RTE_Init(NULL,&Cfg,1,0,1)==PE_INVALID);
    CHECK(Drive_RTE_Init(&RTE,&Cfg,1,0,0)==PE_INVALID && !RTE.is_Init && RTE.PWM.is_Inhibit_Cmd);
    const Struct_Mtr_Param *First=Mtr_Param_Find(MTR_DTPPMSM_01);
    Struct_Mtr Saved=Active.Mtr;
    CHECK(!Mtr_Param_Convert(First,NULL));
    for (int i=0;i<11;++i) {
        Struct_Mtr_Param Record=*First;
        switch (i) {
        case 0: Record.Ver=0; break;
        case 1: Record.Name=NULL; break;
        case 2: Record.e_ID=MTR_NONE; break;
        case 3: Record.Wdg_Shift=0; break;
        case 4: Record.J=NAN; break;
        case 5: Record.J=0; break;
        case 6: Record.e_Basis=(Enum_Mtr_Basis)9; break;
        case 7: Record.Self_Dx=1; break;
        case 8: Record.Self_Qx=1; break;
        case 9: Record.Mutual_Dx=1; break;
        default: Record=*Mtr_Param_Find(MTR_DTPPMSM_02); Record.Self_Dx=Record.Mutual_Dx; break;
        }
        CHECK(!Mtr_Param_Convert(&Record,&Saved) && Saved.Np==Active.Mtr.Np);
    }
    for (int N=0;N<33;++N) {
        Struct_Drive_Cfg Bad=Cfg;
        switch (N) {
        case 0: Bad.Timeout=Bad.PWM_Period; break;
        case 1: Bad.Spd_Div=0; break;
        case 2: Bad.Startup_Timeout=Bad.PWM_Period; break;
        case 3: Bad.Spd_Phase=Bad.Spd_Div; break;
        case 4: Bad.Cmd_Time=Bad.PWM_Period*Bad.Spd_Div-1; break;
        case 5: Bad.Pred_Time=0; break;
        case 6: Bad.Skew_Time=Bad.Pred_Time+1; break;
        case 7: Bad.Theta_Elec_Offs=129*PE_TAU_F; break;
        case 8: Bad.Theta_Mech_Step_Max=0; break;
        case 9: Bad.Theta_Mech_Step_Max=PE_PI_F; break;
        case 10: Bad.Spd_Rate=0; break;
        case 11: Bad.Spd_Max=0; break;
        case 12: Bad.Cur_PI_Volt_Max=0; break;
        case 13: case 14: Bad.Spd_Kp=N==13?NAN:-1; break;
        case 15: case 16: Bad.Spd_Ki=N==15?NAN:-1; break;
        case 17: case 18: Bad.Trq_Rate=N==17?NAN:-1; break;
        case 19: Bad.Release=0; break;
        case 20: Bad.Release=Bad.Sustained; break;
        case 21: Bad.Instant=Bad.Sustained; break;
        case 22: Bad.Instant=INFINITY; break;
        case 23: Bad.is_Bootstrap=true; Bad.Charge_Time=0; break;
        case 24: Bad.is_Bootstrap=true; Bad.Bridge[0].Duty.Low=0.6f; break;
        case 25: Bad.is_Bootstrap=true; Bad.Bridge[1].Duty.High=0.4f; break;
        case 26: Bad.Bridge[0].Cur_Peak_Max=Bad.Sustained; break;
        case 27: Bad.Bridge[1].Cur_Peak_Max=2e18f; Bad.Sustained=3e18f; Bad.Instant=4e18f; break;
        case 28: Bad.Cur_Cmd_Cfg.Trq_Factor_Min=0.7f; break;
        case 29: Bad.Spd_Prot_Fil_Tau=FLT_MAX; break;
        case 30: case 31: case 32:
            Bad.PWM_Period=2000000; Bad.Cmd_Time=20000000; Bad.Timeout=3000000;
            if (N==30) Bad.Spd_Ki=FLT_MAX;
            if (N==31) Bad.Trq_Rate=FLT_MAX;
            if (N==32) Bad.Ki.X[1]=FLT_MAX;
            break;
        }
        CHECK(!ASW_Param_Build(&Bad,8,&Active) && Active.Ver==7 && Active.Derived_Ver==7);
    }
    for (int i=0;i<PE_AXES;++i) {
        Struct_Drive_Cfg Bad=Cfg;
        Bad.Kp.X[i]=-1;
        CHECK(!ASW_Param_Build(&Bad,8,&Active));
        Bad=Cfg; Bad.Ki.X[i]=-1;
        CHECK(!ASW_Param_Build(&Bad,8,&Active) && Active.Ver==7);
    }
    Cfg.Bridge[0].Cur_Peak_Max=2; Cfg.PWM_Period=1;
    CHECK(ASW_Param_Build(&Cfg,9,&Active) && Active.Sample_Time_Offs==0 && Active.Base.Cur_Peak_Max==2);
    return 0;
}

/** @brief 破坏配置或实例配对以检查旧许可失效，再按同一输入比对整拍与分段交接。 */
int Test_Qualification(void)
{
    Struct_Drive_Cfg Cfg = Product_Cfg_Default();
    Struct_Drive_RTE RTE;
    Struct_Drive_Out Out;
    Struct_Drive_Param Param;
    Cfg.e_Mtr=MTR_DTPPMSM_01;
    CHECK(ASW_Param_Build(&Cfg,7,&Param) && Param.Derived_Ver==7);
    /* 两种参数基准的映射及拒绝混填。 */
    CHECK(!Mtr_Param_Find(MTR_NONE));
    const Struct_Mtr_Param *Second=Mtr_Param_Find(MTR_DTPPMSM_02);
    Struct_Mtr Mtr;
    CHECK(Second && Mtr_Param_Convert(Second,&Mtr) && Mtr.Np==5);
    const double Modal[4]={0.0025,0.004,0.0015,0.002};
    for (int i=0;i<4;++i) CHECK(NEAR(Mtr.Inductance.X[i],Modal[i]));
    Struct_Mtr_Param Mixed=*Second;
    Mixed.Modal.X[3]=1;
    CHECK(!Mtr_Param_Convert(&Mixed,&Mtr) && NEAR(Mtr.Inductance.X[3],0.002));
    Mixed=*Mtr_Param_Find(MTR_DTPPMSM_01);
    Mixed.Mutual_Qx=0.002f;
    CHECK(!Mtr_Param_Convert(&Mixed,&Mtr) && Mtr.Np==5);
    CHECK(NEAR(Param.Base.Trq_Factor_Zero_Dx,0.6) && Param.Base.Cur_Peak_Max==3);
    CHECK(Param.Base.Duty[1].Mid==0.5f && Param.Base.Duty[0].Width==Cfg.Bridge[0].Duty.High-Cfg.Bridge[0].Duty.Low);
    Struct_Drive_Cfg Odd=Cfg;
    Odd.PWM_Period=101;
    Struct_Drive_Param Offs;
    CHECK(ASW_Param_Build(&Odd,1,&Offs));
    CHECK(Offs.Sample_Time_Offs==-50*1e-6f && Offs.Center_Time_Offs==151*1e-6f);
    CHECK(fabs(Param.Spd_Ctrl_Scale-9549.2965855)<0.002 && fabs(Param.Spd_Ctrl_Fil_Coff-0.0471)<1e-8);
    CHECK(fabs(Offs.Spd_Ctrl_Scale-9549.2965855/1.01)<0.002 && fabs(Offs.Spd_Ctrl_Fil_Coff-0.047571)<1e-8);
    CHECK(fabs(Param.Spd_Prot_Scale-95492.965855)<0.01 && fabs(Param.Omega_Elec_Scale-0.41887902048)<1e-7);
    CHECK(fabs(Offs.Spd_Prot_Scale-95492.965855/1.01)<0.01);
    /* 十拍最大位移必须严格小于半周，拒绝后不得覆盖上一份完整参数。 */
    Odd.Theta_Mech_Step_Max=PE_PI_F/10;
    CHECK(!ASW_Param_Build(&Odd,2,&Offs) && Offs.Ver==1 && Offs.Derived_Ver==1);
    Odd.Theta_Mech_Step_Max=3;
    CHECK(!ASW_Param_Build(&Odd,2,&Offs) && Offs.Cfg.Theta_Mech_Step_Max==Cfg.Theta_Mech_Step_Max);
    Odd.Theta_Mech_Step_Max=nextafterf(PE_PI_F/10,0);
    CHECK(ASW_Param_Build(&Odd,2,&Offs) && Offs.Ver==2);
    Odd.PWM_Period=2500; Odd.Spd_Div=1; Odd.Spd_Phase=0;
    CHECK(ASW_Param_Build(&Odd,1,&Offs) && Offs.Spd_Ctrl_Fil_Coff==1);
    CHECK(fabsf(Param.Spd_Prot_Fil_Coff-0.39346934f)<1e-6f);
    Cfg.Spd_Prot_Fil_Tau=100e-6f/18.0f;
    CHECK(ASW_Param_Build(&Cfg,7,&Param) && Param.Spd_Prot_Fil_Coff==1.0f);
    Cfg.Spd_Prot_Fil_Tau=1e-6f;
    CHECK(ASW_Param_Build(&Cfg,7,&Param) && Param.Spd_Prot_Fil_Coff==1.0f);
    Cfg.Spd_Prot_Fil_Tau=0;
    CHECK(!ASW_Param_Build(&Cfg,8,&Param) && Param.Ver==7);
    Cfg=Product_Cfg_Default();
    Cfg.Bridge[1].Duty = (Struct_Range){0.6f,0.5f};
    CHECK(!ASW_Param_Build(&Cfg,8,&Param) && Param.Ver==7 && Param.Derived_Ver==7);
    CHECK(Drive_RTE_Init(&RTE,&Cfg,1,0,1)==PE_INVALID && (RTE.Drive.Flt_Latched&PE_F_CONFIG));
    CHECK(!RTE.is_Init && !RTE.Drive.Param.is_Valid && RTE.PWM.is_Inhibit_Cmd);
    Cfg = Product_Cfg_Default();
    Cfg.Cur_Cmd_Cfg.Trq_Factor_Min = 0.6f;
    CHECK(!ASW_Param_Build(&Cfg,8,&Param));
    Cfg = Product_Cfg_Default();
    Cfg.PWM_Period = 2000000;
    Cfg.Timeout = 6000000;
    Cfg.Cmd_Time = 30000000;
    Cfg.Spd_Rate = FLT_MAX;
    CHECK(!ASW_Param_Build(&Cfg,8,&Param));
    Cfg = Product_Cfg_Default();
    Cfg.Ki.X[3] = INFINITY;
    CHECK(!ASW_Param_Build(&Cfg,8,&Param));
    Cfg = Product_Cfg_Default();
    CHECK(Drive_RTE_Init(&RTE,&Cfg,0,0,1)==PE_INVALID && !RTE.is_Init);
    CHECK(RTE.PWM.is_Inhibit_Cmd && RTE.Drive.Flt_Latched==PE_F_CONFIG);
    CHECK(!Test_Startup(&RTE,&Out,1));
    CHECK(Test_Step(&RTE,Test_Frame(&RTE,4),&Out)==PE_OK && !RTE.PWM.is_Inhibit_Cmd);
    CHECK(!Drive_Ctrl_Param_Matches(NULL,&Param) && !Drive_Ctrl_Param_Matches(&RTE.Drive,NULL));
    CHECK(Drive_Ctrl_Init(NULL,1,&Param)==PE_INVALID);
    /* 独立初始化失败时旧许可不可继续使用。 */
    for (int k=0;k<4;++k) {
        Struct_Drive_State Copy=RTE.Drive;
        Struct_Drive_Param Arg=(*Param_Active_Get(&RTE));
        if (k==2) Arg.Ver=0;
        if (k==3) ++Arg.Derived_Ver;
        CHECK(Drive_Ctrl_Init(&Copy,k==0 ? 0U : 1U,k==1 ? NULL : &Arg)==PE_INVALID);
        CHECK(Copy.Flt_Latched==PE_F_CONFIG && !Copy.Param.is_Valid && !Copy.Inst);
    }
    for (int N=0; N<6; ++N) {
        /* 独立入口分别接收状态与参数。保持运行实例只读。 */
        Struct_Drive_State State = RTE.Drive;
        Struct_Drive_Param Group = (*Param_Active_Get(&RTE));
        Struct_Drive_In Sample = Test_Frame(&RTE,5);
        if (N==0 || N==5) State.Param.is_Valid = false;
        if (N==1) State.Param.Inst++;
        if (N==2) State.Param.e_Mtr = MTR_DTPPMSM_02;
        if (N==3) State.Param.Ver++;
        if (N==4) Group.Derived_Ver++;
        if (N==5) Sample.Trip_Bridge_Mask = 1;
        CHECK(!Drive_Ctrl_Param_Matches(&State,&Group));
        Out = Stale;
        CHECK(Drive_Ctrl_Step(&State,&Group,&Sample,false,&Out)==PE_OK && Out.e_Mode==PE_FAILURE);
        CHECK(Out.Flt==(PE_F_CONFIG|(N==5 ? PE_F_TRIP : 0)));
        CHECK(!Out.Gate_Req.is_Valid && !Out.Gate_Req.is_Permit && Out.Gate_Req.e_Gate==PE_GATE_OFF);
        CHECK(!State.Ctrl.Cur.is_Fbk_Pre_Valid && State.First_Evt==5 && State.First_Cause==Out.Flt);
        Sample = Test_Frame(&RTE,6);
        Sample.Drive_Cmd.is_Enb = false;
        Sample.Drive_Cmd.is_Rst = Sample.is_Rst_Authorized = true;
        CHECK(Drive_Ctrl_Step(&State,Param_Active_Get(&RTE),&Sample,false,&Out)==PE_OK && (Out.Flt&PE_F_CONFIG));
    }
    Struct_Drive_RTE Other;
    CHECK(!Test_Startup(&Other,&Out,2));
    CHECK(Drive_Ctrl_Param_Matches(&RTE.Drive,Param_Active_Get(&Other)));
    Struct_Drive_In Wrong = Test_Frame(&Other,5);
    CHECK(Test_Step(&RTE,Wrong,&Out)==PE_OK && (Out.Flt&PE_F_FRAME) && RTE.PWM.is_Inhibit_Cmd);
    Struct_Drive_State Invalid = {0};
    CHECK(Drive_Ctrl_Step(&Invalid,&Param,&Wrong,false,&Out)==PE_INVALID && Test_Cleared(&Out));
    Struct_Drive_Param Zero = {0};
    CHECK(Drive_Ctrl_Step(&RTE.Drive,&Zero,&Wrong,false,&Out)==PE_INVALID && Test_Cleared(&Out));
    Cfg = Product_Cfg_Default();
    Cfg.is_Bootstrap = true;
    CHECK(Drive_RTE_Init(&RTE,&Cfg,1,0,1)==PE_OK);
    for (uint32_t k=0; k<3; ++k) CHECK(Test_Step(&RTE,Test_Frame(&RTE,k),&Out)==PE_OK);
    Struct_Drive_In In = Test_Frame(&RTE,3);
    Struct_Drive_State Unbound = RTE.Drive;
    Unbound.Param.is_Valid = false;
    CHECK(Drive_Ctrl_Step(&Unbound,Param_Active_Get(&RTE),&In,false,&Out)==PE_OK);
    CHECK(Out.Flt==PE_F_CONFIG && Out.e_Mode==PE_FAILURE && Out.Gate_Req.e_Gate==PE_GATE_OFF);
    CHECK(!Test_Startup(&RTE,&Out,1));
    In = Test_Frame(&RTE,4);
    Struct_Drive_In Prepared;
    Struct_Window_State Window = PC_Window_Build(&In);
    Struct_Drive_RTE Fast = RTE;
    Struct_Drive_Out Ref;
    CHECK(Test_Step(&Fast,In,&Ref)==PE_OK);
    CHECK(Drive_RTE_Begin(&RTE,&In,&Window,&Out,&Prepared)==PE_OK);
    CHECK(Drive_Ctrl_Step(&RTE.Drive,Param_Active_Get(&RTE),&Prepared,RTE.is_Spd_Due,&Out)==PE_OK && Out.Gate_Req.is_Valid);
    CHECK(Drive_RTE_Finish(&RTE,&Prepared,&Window,&Out,PE_OK)==PE_OK);
    CHECK(!Out.Flt && Out.Gate_Req.is_Valid && !RTE.PWM.is_Inhibit_Cmd && RTE.Calls==Fast.Calls);
    CHECK(!memcmp(RTE.PWM.Cmp,Fast.PWM.Cmp,sizeof RTE.PWM.Cmp));
    CHECK(!memcmp(&Out.Gate_Req.Duty,&Ref.Gate_Req.Duty,sizeof Out.Gate_Req.Duty));
    CHECK(!memcmp(&RTE.Drive.Ctrl.Cur.Integral,&Fast.Drive.Ctrl.Cur.Integral,sizeof RTE.Drive.Ctrl.Cur.Integral));
    /* 错配来自外部帧或窗口。中间的 ASW 请求保持只读。 */
    for (int i=0;i<9;++i) {
        Struct_Drive_RTE RTE_B = RTE;
        In = Test_Frame(&RTE_B,5); Window = PC_Window_Build(&In);
        if (i==0) In.Drive_Cmd.is_Valid=false;
        if (i==1) Window.PWM_Available_Mask=31;
        if (i==2) In.Drive_Cmd.is_Enb=false;
        if (i==3) ++In.Inst;
        if (i==4) ++Window.Clk;
        if (i==5) In.Evt=RTE_B.Evt;
        if (i==6) ++In.Ver;
        if (i==7) ++Window.Load_ID;
        if (i==8) In.Drive_Cmd.Target=NAN;
        Enum_Status e_Status=Drive_RTE_Begin(&RTE_B,&In,&Window,&Out,&Prepared);
        if (i==5) {
            CHECK(e_Status==PE_DUPLICATE && RTE_B.Calls==RTE.Calls);
            continue;
        }
        if (i==4 || i==7) {
            CHECK(e_Status==PE_REJECTED && RTE_B.PWM.is_Inhibit_Cmd && !Out.Flt);
            continue;
        }
        CHECK(e_Status==PE_OK);
        CHECK(Drive_Ctrl_Step(&RTE_B.Drive,Param_Active_Get(&RTE_B),&Prepared,RTE_B.is_Spd_Due,&Out)==PE_OK);
        CHECK(Drive_RTE_Finish(&RTE_B,&Prepared,&Window,&Out,PE_OK)==PE_OK && RTE_B.PWM.is_Inhibit_Cmd);
        CHECK(Out.Flt==(i==0 ? PE_F_LINK : i==3 || i==6 ? PE_F_FRAME : 0));
        CHECK(Out.Gate_Req.is_Valid==(i==1));
        CHECK(!memcmp(RTE.PWM.Cmp,RTE_B.PWM.Cmp,sizeof RTE.PWM.Cmp));
    }
    CHECK(!Test_Cfg_Edge());
    return 0;
}
