/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file Test_F28335_ADC.c
 * @brief F28335 采样质量、启动校零与停机配置切换测试。
 *
 * @note 无参 int 检查函数以 0 表示通过，非零表示失败。
 */

#include "Test_F28335_Drv_Internal.h"
#include <float.h>

/**
 * @brief 初始化原码采集并推进到校零阶段。
 *
 * @param[out]  Target  本实例的板级采集、通信与控制上下文
 * @param[out]  Raw     板级原码帧及采集状态
 *
 * @return 检查通过返回 0，断言失败返回非零值。
 */
static int Test_ADC_Zero_Begin(Struct_F28335_Target *Target, Struct_F28335_Raw *Raw)
{
    const Struct_Drive_Cfg Cfg = Product_Cfg_Default();
    SysCtrlRegs.PCLKCR0.bit.TBCLKSYNC = 0;
    CHECK(F28335_Target_Init(Target, &Cfg) == PE_OK && F28335_Drv_Init(Target->TBPRD));
    *Raw = Test_Sample();
    Raw->IRQ_Time = 0;
    for (unsigned i = 0; i <= 1200; ++i) {
        Raw->IRQ_Time += 100;
        CHECK(F28335_Target_IO_Step(Target, Raw) == PE_OK && !Target->Out.Flt);
        F28335_Target_Finish(Target, 0);
        CHECK(Target->Out.e_Mode == (i < 1200 ? PE_INIT : PE_ADC_CALIB));
        CHECK(!Target->In.is_Offs_OK && !Target->Zero.Cnt && Target->RTE.PWM.is_Inhibit_Cmd);
        CHECK(!Target->RTE.Drive.Cur_Phs_Flt[0].is_Release_OK);
    }
    return 0;
}

/** @brief 分别检查第 1000 个样本形成候选、出口提交零点和下一拍首次使用零点。 */
int Test_ADC_Zero(void)
{
    Struct_F28335_Target Target;
    Struct_F28335_Raw Raw;
    CHECK(!Test_ADC_Zero_Begin(&Target, &Raw));
    Struct_F28335_Target Drift=Target;
    Struct_F28335_Raw Falling=Raw;
    for (int k=0;k<2;++k) {
        Falling.IRQ_Time+=100;
        Falling.ADC[1]=(uint16_t)(2201-k);
        CHECK(F28335_Target_IO_Step(&Drift,&Falling)==PE_OK && !Drift.Out.Flt);
        F28335_Target_Finish(&Drift,0);
    }
    CHECK(Drift.Zero.Low[0]<Drift.Zero.High[0] && !Drift.Zero.is_Ready);
    const double Scale = 3.0/4095.0 * (2796.0*3.0/4095.0/2.048);
    for (int i = 0; i < 1000; ++i) {
        Raw.IRQ_Time += 100;
        Raw.ADC[1] = (uint16_t)(2200 + 2*(i % 2));
        CHECK(F28335_Target_IO_Step(&Target, &Raw) == PE_OK && !Target.Out.Flt && Target.Out.e_Mode == PE_ADC_CALIB);
        CHECK(!Target.Zero.is_Ready && !Target.In.is_Offs_OK && !Target.Out.Gate_Req.is_Valid);
        CHECK(Target.Zero.is_Pending == (i == 999));
        F28335_Target_Finish(&Target, 0);
    }
    CHECK(Target.Zero.is_Ready && !Target.Zero.is_Pending && Target.Zero.Cnt == 1000);
    for (int i = 0; i < 8; ++i)
        CHECK(NEAR(Target.Zero.Offs[i], (2195 + i*10 + (i == 0))*Scale));
    Raw.IRQ_Time += 100;
    Raw.ADC[1] = 2201;
    CHECK(F28335_Target_IO_Step(&Target, &Raw) == PE_OK && Target.In.is_Offs_OK && Target.Out.e_Mode == PE_STANDBY);
    for (int i = 0; i < 6; ++i) CHECK(fabsf(Target.In.Cur_Phs_Meas.X[i]) < 0.0001f);
    CHECK(fabsf(Target.Dc_Cur[0]) < 0.0001f && fabsf(Target.Dc_Cur[1]) < 0.0001f);
    Raw.IRQ_Time += 100;
    Raw.ADC[1] += 100;
    Raw.ADC[8] -= 100;
    CHECK(F28335_Target_IO_Step(&Target, &Raw) == PE_OK && !Target.Out.Flt);
    CHECK(fabs(Target.In.Cur_Phs_Meas.X[0] - 100*Scale*24.99) < 0.0001 &&
          fabs(Target.Dc_Cur[1] + 100*Scale*24.99) < 0.0001);
    CHECK(Target.Zero.Cnt == 1000 && Target.RTE.PWM.is_Inhibit_Cmd && !Target.Out.Gate_Req.is_Valid);
    return 0;
}

/** @brief 逐项破坏采样和静止条件，并在末拍出口注入跳闸，核对失败原因和未提交的零点。 */
int Test_ADC_Zero_Fail(void)
{
    Struct_F28335_Target Start, Target;
    Struct_F28335_Raw Raw;
    CHECK(!Test_ADC_Zero_Begin(&Start, &Raw));
    Raw.IRQ_Time += 100;
    CHECK(F28335_Target_IO_Step(&Start, &Raw) == PE_OK && Start.Zero.Cnt == 1);
    F28335_Target_Finish(&Start, 0);
    for (int i = 0; i < 8; ++i) {
        Target = Start;
        Struct_F28335_Raw Bad = Raw;
        Bad.IRQ_Time += 100;
        switch (i) {
        case 0: Bad.ADC[8] = 4095; break; /* Idc2 */
        case 1: Bad.ADC[0] = 2450; break; /* Ib */
        case 2: Bad.ADC[7] += 20; break;  /* Idc1 */
        case 3: Bad.Pos_Word += 3U << 4; break;
        case 4: Bad.is_ADC_Ready = false; break;
        case 5: Bad.is_PWM_Inhibited = false; break;
        case 6: Bad.RDC_Flt = PE_RDC_DOS_RANGE; break;
        case 7: Bad.Pos_Word -= 3U << 4; break;
        }
        CHECK(F28335_Target_IO_Step(&Target, &Bad) == PE_OK && Target.Out.e_Mode == PE_FAILURE);
        F28335_Target_Finish(&Target, 0);
        CHECK((Target.Out.Flt & PE_F_CONFIG) && !Target.Zero.is_Ready && Target.Zero.Cnt == 1);
        CHECK(!Target.In.is_Offs_OK && !Target.Out.Gate_Req.is_Valid && Target.RTE.PWM.is_Inhibit_Cmd);
        if (i == 0) CHECK(Target.Zero.Bad_Ch_Mask == 128 && (Target.Zero.Reason & PE_ZERO_INPUT));
        if (i == 1) CHECK(Target.Zero.Bad_Ch_Mask == 2 && (Target.Zero.Reason & PE_ZERO_RANGE));
        if (i == 2) CHECK(Target.Zero.Bad_Ch_Mask == 64 && (Target.Zero.Reason & PE_ZERO_SPREAD));
        if (i == 3 || i == 7) CHECK(Target.Zero.Reason & PE_ZERO_MOVING);
        for (int j = 0; j < 8; ++j) CHECK(Target.Zero.Offs[j] == 1.65f);
    }
    Target = Start;
    Struct_F28335_Raw Both = Raw;
    Both.IRQ_Time += 100;
    Both.is_ADC_Ready = false;
    Both.Trip_Phs_Mask = 32;
    CHECK(F28335_Target_IO_Step(&Target,&Both)==PE_OK);
    F28335_Target_Finish(&Target,0);
    CHECK((Target.Out.Flt&(PE_F_TRIP|PE_F_CONFIG))==(PE_F_TRIP|PE_F_CONFIG));
    CHECK(Target.Out.e_Mode==PE_FAILURE && !Target.Zero.is_Ready &&
          !Target.Out.Gate_Req.is_Permit && Target.RTE.PWM.is_Inhibit_Cmd);
    CHECK(Target.RTE.Drive.First_Cause==Target.Out.Flt && Target.RTE.Drive.First_Evt==Target.In.Evt);
    CHECK(Target.In.ADC.Reason==PE_ADC_MISSING && !Target.In.Sample && !Target.In.ADC.Sample);
    CHECK(!Target.In.ADC.Received_Mask && !Target.In.ADC.Time &&
          !Target.In.Cur_Phs_Valid_Mask && !Target.In.Dc_Bus_Volt_Valid_Mask);
    for (int i=0; i<6; ++i) CHECK(!Target.In.Identity[i] && !Target.In.Cur_Phs_Meas.X[i]);
    Target = Start;
    Target.RTE.Drive.Entered_Time = Raw.IRQ_Time + 100 - PE_STARTUP_LIMIT_US;
    Raw.IRQ_Time += 100;
    CHECK(F28335_Target_IO_Step(&Target, &Raw) == PE_OK && (Target.Out.Flt & PE_F_TIMEOUT));
    CHECK((Target.Zero.Reason & PE_ZERO_EXPIRED) && Target.Zero.Cnt == 1);
    for (int i = 1; i < 1000; ++i) {
        if (i == 999) {
            const Struct_F28335_Raw Clean = Raw;
            Target = Start;
            Raw.is_PWM_Inhibited = false;
            CHECK(F28335_Target_IO_Step(&Target,&Raw)==PE_OK);
            F28335_Target_Finish(&Target,0);
            CHECK(!Target.Zero.is_Ready && !Target.Zero.is_Pending && (Target.Zero.Reason & PE_ZERO_INTERRUPTED));
            Raw = Clean;
        }
        CHECK(F28335_Target_IO_Step(&Start, &Raw) == PE_OK);
        if (i != 999) F28335_Target_Finish(&Start, 0);
        Raw.IRQ_Time += 100;
    }
    CHECK(Start.Zero.is_Pending && Start.Zero.Cnt == PE_ZERO_SAMPLES);
    /* 末拍已完成采样。逐相在出口引入新的真实跳闸。 */
    for (int i=0; i<6; ++i) {
        Target=Start;
        F28335_Target_Finish(&Target,(uint16_t)(1U<<i));
        CHECK(!Target.Zero.is_Ready && !Target.Zero.is_Pending && (Target.Zero.Reason&PE_ZERO_INTERRUPTED));
        CHECK(Target.Out.Flt==PE_F_TRIP && Target.RTE.PWM.is_Inhibit_Cmd);
        for (int j=0; j<8; ++j) CHECK(Target.Zero.Offs[j]==1.65f);
    }
    Target = Start;
    F28335_Target_Finish(&Target, 0);
    CHECK(Target.Zero.is_Ready && !Target.Zero.is_Pending && !Target.Zero.Reason);
    F28335_Target_Finish(&Start, 32);
    CHECK(!Start.Zero.is_Ready && !Start.Zero.is_Pending && Start.Out.e_Mode == PE_FAILURE);
    CHECK(Start.Out.Flt == PE_F_TRIP && (Start.Zero.Reason & PE_ZERO_INTERRUPTED));
    for (int j = 0; j < 8; ++j) CHECK(Start.Zero.Offs[j] == 1.65f);
    return 0;
}

/**
 * @brief 用彼此可辨的地码、信号码和手动参数逐组核对零码来源、倍率和换算结果。
 *
 * 固定信号码 2064、实测地线 16。第三组专门区分乘单精度倒数与直接除法。
 */
int Test_ADC_Sources(void)
{
    static const uint16_t Refs[] = {2816,2800,2766};
    static const float Expected[3][4] = {
        {1.4911648035049438f, 1.5086408853530884f, 1.4853626489639282f, 1.5027706623077393f},
        {1.4911648035049438f, 1.5000201463699341f, 1.4853626489639282f, 1.4941835403442383f},
        {1.4911648035049438f, 1.4817007780075073f, 1.4853626489639282f, 1.475935459136963f}
    };
    const Struct_Drive_Cfg Cfg = Product_Cfg_Default();
    for (int i = 0; i < 4; ++i) {
        Struct_F28335_Target Target;
        SysCtrlRegs.PCLKCR0.bit.TBCLKSYNC = 0;
        CHECK(F28335_Target_Init(&Target,&Cfg)==PE_OK && F28335_Drv_Init(Target.TBPRD));
        const Struct_ADC_Cfg ADC_Cfg = {i<2 ? PE_ADC_MANUAL : PE_ADC_AUTO,
                                  i%2 ? PE_ADC_AUTO : PE_ADC_MANUAL,8,0.99f};
        CHECK(F28335_ADC_Cfg_Apply(&Target,&ADC_Cfg,1,0,true,true)==PE_OK);
        Struct_F28335_Raw Raw = Test_Sample();
        Raw.ADC[1]=2064;
        Raw.ADC[10]=16;
        for (int N=0; N<3; ++N) {
            Raw.IRQ_Time=(uint32_t)(N+1)*100;
            Raw.ADC[11]=Refs[N];
            CHECK(F28335_Target_IO_Step(&Target,&Raw)==PE_OK && !Target.Out.Flt);
            CHECK(Target.In.ADC.Ver==2 && Target.In.ADC.Sample==Target.In.Sample);
            CHECK(Target.ADC.Frame.Manual_Mask==(unsigned)((i<2 ? 1 : 0)+(i%2 ? 0 : 2)));
            CHECK(Target.ADC.Frame.Volt[0]==Expected[N][i]);
            if (N==2 && i%2) CHECK(Target.ADC.Frame.Gain==0.9837167263031006f);
            CHECK(Target.ADC.Frame.Zero_Code==(i<2 ? 8 : 16) && Target.ADC.Frame.Scale>0);
            CHECK(!memcmp(Target.ADC.Frame.Raw,Raw.ADC,sizeof Raw.ADC));
            F28335_Target_Finish(&Target, 0);
        }
        for (int N=0; N<2; ++N) {
            Struct_F28335_Target Bad=Target;
            Raw.IRQ_Time=400;
            Raw.ADC[11]=N ? 4095 : 16;
            Raw.ADC[2]=4095;
            CHECK(F28335_Target_IO_Step(&Bad,&Raw)==PE_OK && Bad.Out.e_Mode==PE_FAILURE);
            CHECK(Bad.In.ADC.Reason==PE_ADC_REFERENCE && Bad.In.ADC.Failed_Mask==255);
            CHECK(Bad.In.ADC.Sat_Mask==8 && !Bad.In.Cur_Phs_Valid_Mask && !Bad.In.Dc_Bus_Volt_Valid_Mask);
            CHECK(!Bad.ADC.Frame.Scale && Bad.ADC.Frame.Manual_Mask==Target.ADC.Frame.Manual_Mask);
            CHECK(!Bad.In.ADC.Low_Mask && !Bad.In.ADC.High_Mask && Bad.ADC.First_Data.Raw[11]==Raw.ADC[11]);
            CHECK((Bad.Out.Flt&(PE_F_SENSOR|PE_F_BUS))==(PE_F_SENSOR|PE_F_BUS));
        }
    }
    Struct_ADC_Setup Setup={0};
    Struct_ADC_Cfg Cfg_A={PE_ADC_AUTO,PE_ADC_MANUAL,0,0.55f};
    CHECK(!ADC_Prepare(NULL,1,&Setup) && !ADC_Prepare(&Cfg_A,1,NULL));
    CHECK(!ADC_Prepare(&Cfg_A,0,&Setup));
    Struct_F28335_Target Board;
    CHECK(F28335_Target_Init(&Board,&Cfg)==PE_OK && F28335_ADC_Cfg_Apply(&Board,&Cfg_A,1,0,true,true)==PE_OK);
    Struct_F28335_Raw Sat=Test_Sample(); Sat.ADC[1]=4095;
    CHECK(F28335_Target_IO_Step(&Board,&Sat)==PE_WAIT && Board.In.ADC.Sat_Mask==1);
    CHECK(!Board.In.ADC.High_Mask && !(Board.In.ADC.Recovery_Mask&1));
    Cfg_A.Gain=nextafterf(0,1);
    CHECK(!ADC_Prepare(&Cfg_A,2,&Setup));
    Cfg_A.Gain=FLT_MAX;
    CHECK(!ADC_Prepare(&Cfg_A,2,&Setup) && !Setup.Ver);
    return 0;
}

/**
 * @brief 以有效采样完成校零并进入待机。
 *
 * 用真实的校零调度到达待机，不能靠写 ready 位获得控制资格。
 *
 * @param[out]  Target  本实例的板级采集、通信与控制上下文
 * @param[out]  Raw     板级原码帧及采集状态
 *
 * @return 检查通过返回 0，断言失败返回非零值。
 */
static int Test_Standby_ADC(Struct_F28335_Target *Target, Struct_F28335_Raw *Raw)
{
    CHECK(!Test_ADC_Zero_Begin(Target,Raw));
    for (unsigned i=0; i<=PE_ZERO_SAMPLES; ++i) {
        Raw->IRQ_Time+=100;
        CHECK(F28335_Target_IO_Step(Target,Raw)==PE_OK && !Target->Out.Flt);
        F28335_Target_Finish(Target, 0);
    }
    CHECK(Target->RTE.Drive.e_Mode==PE_STANDBY && Target->Zero.is_Ready && Target->In.is_Offs_OK);
    return 0;
}

/** @brief 从已校零待机态改变重配前提，核对拒绝时保留旧版、成功后重新等待校零。 */
int Test_ADC_Switch(void)
{
    Struct_F28335_Target Target;
    Struct_F28335_Raw Raw;
    CHECK(!Test_Standby_ADC(&Target,&Raw));
    const Struct_ADC_Cfg Req={PE_ADC_MANUAL,PE_ADC_MANUAL,5,1};
    Struct_F28335_Target Blank={0};
    CHECK(F28335_ADC_Cfg_Apply(NULL,&Req,1,0,true,true)==PE_INVALID);
    CHECK(F28335_ADC_Cfg_Apply(&Blank,&Req,1,0,true,true)==PE_INVALID);
    CHECK(F28335_ADC_Cfg_Apply(&Target,NULL,1,0,true,true)==PE_INVALID);
    Struct_F28335_Target Busy=Target;
    Struct_Param_Calib Edit={1,1,1,true,PE_EDIT,0.3f,{{2,2,2,2}},0};
    CHECK(Param_Calib_Req(&Busy.RTE,Edit)==PE_QUEUED);
    CHECK(F28335_ADC_Cfg_Apply(&Busy,&Req,1,0,true,true)==PE_REJECTED);
    CHECK(Param_Calib_Idle_Step(&Busy.RTE)==PE_IDLE);
    Edit.e_Action=PE_APPLY; ++Edit.ID;
    CHECK(Param_Calib_Step(&Busy.RTE,Edit)==PE_READY);
    CHECK(F28335_ADC_Cfg_Apply(&Busy,&Req,1,0,true,true)==PE_REJECTED);
    CHECK(Busy.RTE.Param_Calib.e_Status==PE_READY && Busy.ADC.Active.Ver==1);
    const uint32_t Now=Raw.IRQ_Time+20000;
    for (int N=0;N<7;++N) {
        Struct_ADC_Cfg Bad=Req;
        if (N==0) Bad.Gain=0;
        if (N==1) Bad.Gain=NAN;
        if (N==2) Bad.Zero_Code=INFINITY;
        if (N==3) Bad.Zero_Code=-1;
        if (N==4) Bad.Zero_Code=4095;
        if (N==5) Bad.e_Gain_Src=(Enum_ADC_Src)8;
        if (N==6) Bad.e_Zero_Src=(Enum_ADC_Src)8;
        CHECK(F28335_ADC_Cfg_Apply(&Target,&Bad,1,Now,true,true)==PE_INVALID);
        CHECK(Target.Zero.is_Ready && Target.ADC.Active.Ver==1 && Target.RTE.is_Acquired);
    }
    CHECK(F28335_ADC_Cfg_Apply(&Target,&Req,1,Now,true,false)==PE_REJECTED);
    CHECK(Target.ADC.Active.Ver==1 && Target.Zero.is_Ready && Target.RTE.is_Acquired);
    Target.In.is_PWM_Inhibited = false;
    CHECK(F28335_ADC_Cfg_Apply(&Target,&Req,1,Now,true,true)==PE_REJECTED);
    Target.In.is_PWM_Inhibited = true;
    Target.RTE.PWM.is_Inhibit_Cmd = false;
    CHECK(F28335_ADC_Cfg_Apply(&Target,&Req,1,Now,true,true)==PE_REJECTED);
    Target.RTE.PWM.is_Inhibit_Cmd = true;
    CHECK(F28335_ADC_Cfg_Apply(&Target,&Req,1,Now,false,true)==PE_REJECTED);
    const uint32_t Ctrl_Ver=Param_Active_Get(&Target.RTE)->Ver;
    CHECK(F28335_ADC_Cfg_Apply(&Target,&Req,2,Now,true,true)==PE_REJECTED);
    Struct_F28335_Target Running=Target;
    Running.RTE.Drive.e_Mode=PE_RUN;
    CHECK(F28335_ADC_Cfg_Apply(&Running,&Req,1,Now,true,true)==PE_REJECTED);
    CHECK(Running.Zero.is_Ready && Running.ADC.Active.Ver==1);
    /* 停机后已有的历史记录只作重建输入，不参与控制或校零。 */
    Target.RTE.Drive.First_Cause=PE_F_TRIP;
    Target.RTE.Drive.First_Evt=7;
    Target.RTE.Drive.Trip_Bridge_Mask=1;
    Target.ADC.is_Recorded=true;
    Target.ADC.First.Evt=9;
    Target.ADC.First_Data.Raw[3]=4095;
    Target.RDC.Failed=2;
    const uint32_t Entries=Target.Entries, Samples=Target.Samples;
    const uint32_t Control_Calls=Target.RTE.Calls;
    const Struct_Drive_Param Before=(*Param_Active_Get(&Target.RTE));
    CHECK(Control_Calls && Target.RTE.Drive.Motion.is_Pos_Seen);
    CHECK(F28335_ADC_Cfg_Apply(&Target,&Req,1,Now,true,true)==PE_OK);
    CHECK(!Target.RTE.Cnt && !Target.RTE.is_Spd_Due && Target.RTE.Start_Time==Now && Target.RTE.Drive.ADC_Ver==2);
    CHECK(Target.RTE.Drive.First_Cause==PE_F_TRIP &&
          Target.RTE.Drive.First_Evt==7 && !Target.RTE.Drive.Trip_Bridge_Mask);
    CHECK(Target.Entries==Entries && Target.Samples==Samples && Target.RDC.Failed==2 && !Target.RDC.is_History);
    CHECK(Target.ADC.is_Recorded && Target.ADC.First.Evt==9 && Target.ADC.First_Data.Raw[3]==4095);
    CHECK(!Target.Zero.is_Ready && !Target.Zero.Cnt && !Target.RTE.is_Acquired && !Target.In.is_Present);
    CHECK(Target.RTE.Drive.e_Mode==PE_SLEEP && Target.RTE.PWM.is_Inhibit_Cmd && Target.ADC.Active.Ver==2);
    CHECK(Param_Active_Get(&Target.RTE)->Ver==Ctrl_Ver && Target.RTE.Drive.Param.Ver==Ctrl_Ver);
    CHECK(Target.RTE.Calls==Control_Calls && !Target.RTE.Drive.Motion.is_Pos_Seen);
    CHECK(Drive_Ctrl_Param_Matches(&Target.RTE.Drive,Param_Active_Get(&Target.RTE)));
    CHECK(Param_Active_Get(&Target.RTE)->Cfg.e_Mtr==Before.Cfg.e_Mtr && Param_Active_Get(&Target.RTE)->Mtr.Np==Before.Mtr.Np);
    CHECK(Param_Active_Get(&Target.RTE)->Omega_Elec_Scale==Before.Omega_Elec_Scale &&
          Param_Active_Get(&Target.RTE)->Mtr.Rs==Before.Mtr.Rs && Param_Active_Get(&Target.RTE)->Mtr.Psif==Before.Mtr.Psif);
    for (int i=0;i<PE_AXES;++i)
        CHECK(Param_Active_Get(&Target.RTE)->Mtr.Inductance.X[i]==Before.Mtr.Inductance.X[i]);
    CHECK(!Target.Out.Gate_Req.is_Valid && Target.RTE.PWM.is_Inhibit_Cmd);
    for (int j=0;j<8;++j) CHECK(Target.Zero.Offs[j]==1.65f);
    const uint32_t Calls=Target.RTE.Calls;
    Raw.IRQ_Time=Now;
    Raw.is_ADC_Ready=false;
    CHECK(F28335_Target_IO_Step(&Target,&Raw)==PE_WAIT && Target.RTE.Calls==Calls && Target.In.ADC.Reason==PE_ADC_MISSING);
    Raw.is_ADC_Ready=true;
    for (int k=0;k<2202;++k) {
        Raw.IRQ_Time+=100;
        CHECK(F28335_Target_IO_Step(&Target,&Raw)==PE_OK && !Target.Out.Flt && Target.In.ADC.Ver==2);
        CHECK(!Target.Out.Gate_Req.is_Valid && Target.In.is_Offs_OK==(k==2201));
        CHECK(Target.Zero.is_Pending==(k==2200));
        F28335_Target_Finish(&Target, 0);
        CHECK(Target.Zero.is_Ready==(k>=2200));
    }
    CHECK(Target.Out.e_Mode==PE_STANDBY && Target.Zero.Cnt==1000);

    /* 两种入口共用 RTE 时，未经过板级分派也可能已经离开 SLEEP。 */
    Struct_Drive_Cfg Cfg=Product_Cfg_Default();
    Struct_F28335_Target Shared;
    CHECK(F28335_Target_Init(&Shared,&Cfg)==PE_OK);
    Struct_Drive_In Ext=PC_Frame_Build(&Shared.RTE,0,0,Test_Bus,3);
    Struct_Window_State Window=PC_Window_Build(&Ext);
    CHECK(Drive_RTE_Step(&Shared.RTE,&Ext,&Window,&Shared.Out)==PE_OK);
    CHECK(!Shared.Entries && Shared.RTE.Drive.e_Mode==PE_INIT);
    CHECK(F28335_ADC_Cfg_Apply(&Shared,&Req,1,0,true,true)==PE_REJECTED);
    CHECK(Shared.ADC.Active.Ver==1 && Shared.RTE.Drive.e_Mode==PE_INIT);

    /* 02 号机冷启动后将 ADC 切至末版，重绑不能回到默认的 01 号机。 */
    Cfg.e_Mtr=MTR_DTPPMSM_02;
    CHECK(F28335_Target_Init(&Shared,&Cfg)==PE_OK);
    CHECK(ADC_Prepare(&Req,UINT32_MAX-1U,&Shared.ADC.Active));
    Shared.RTE.Drive.ADC_Ver=Shared.ADC.Active.Ver;
    CHECK(F28335_ADC_Cfg_Apply(&Shared,&Req,UINT32_MAX-1U,0,true,true)==PE_OK);
    CHECK(Param_Active_Get(&Shared.RTE)->Cfg.e_Mtr==MTR_DTPPMSM_02 && Shared.RTE.Drive.Param.e_Mtr==MTR_DTPPMSM_02);
    CHECK(Param_Active_Get(&Shared.RTE)->Mtr.Np==5 && fabs(Param_Active_Get(&Shared.RTE)->Omega_Elec_Scale-0.52359877560)<1e-7);
    CHECK(F28335_ADC_Cfg_Apply(&Shared,&Req,UINT32_MAX,0,true,true)==PE_REJECTED);
    CHECK(Shared.RTE.Drive.ADC_Ver==UINT32_MAX && Shared.ADC.Active.Ver==UINT32_MAX);
    return 0;
}

/** @brief 对照缺帧和单通道异常，检查本拍有效掩码变化及首次异常原码是否仍冻结。 */
int Test_ADC_Evidence(void)
{
    const float Values[]={nextafterf(0.6f,0),0.6f,nextafterf(0.6f,1),
                          nextafterf(2.8f,0),2.8f,nextafterf(2.8f,3)};
    for (int i=0;i<6;++i) {
        Struct_ADC_Quality ADC_Quality={0};
        CHECK(ADC_Cur_Window_Step(&F28335_ADC_Board,Values[i],8,&ADC_Quality)==(i>=2 && i<=4));
        CHECK(ADC_Quality.Low_Mask==(i<2 ? 8 : 0) && ADC_Quality.High_Mask==(i==5 ? 8 : 0));
        CHECK(!ADC_Quality.Recovery_Mask && !ADC_Quality.Failed_Mask);
    }
    const Struct_Drive_Cfg Cfg = Product_Cfg_Default();
    Struct_F28335_Target Target;
    CHECK(F28335_Target_Init(&Target,&Cfg)==PE_OK && F28335_Drv_Init(Target.TBPRD));
    Struct_F28335_Raw Raw=Test_Sample();
    Raw.IRQ_Time=100;
    Raw.ADC[2]=4095;
    CHECK(F28335_Target_IO_Step(&Target,&Raw)==PE_WAIT && !Target.RTE.Calls && Target.RTE.PWM.is_Inhibit_Cmd);
    CHECK(Target.In.Cur_Phs_Valid_Mask==0x37 && Target.In.ADC.Sat_Mask==8 && Target.In.ADC.High_Mask==8);
    CHECK(Target.ADC.is_Recorded && Target.ADC.First.Evt==0 && Target.ADC.First_Data.Raw[2]==4095);
    CHECK(Target.ADC.Frame.Volt[3]>2.8f && Target.In.ADC.Time==50 && !Target.In.ADC.Failed_Mask);
    Raw.ADC[2]=4096;
    Raw.IRQ_Time+=100;
    CHECK(F28335_Target_IO_Step(&Target,&Raw)==PE_WAIT && Target.In.ADC.Failed_Mask==8);
    CHECK(!Target.In.ADC.High_Mask && !Target.In.ADC.Low_Mask && !Target.In.ADC.Sat_Mask);
    CHECK(!Target.ADC.Frame.Volt[3] && Target.ADC.First_Data.Raw[2]==4095);
    Raw.ADC[2]=0;
    Raw.ADC[9]=4095;
    Raw.IRQ_Time+=100;
    CHECK(F28335_Target_IO_Step(&Target,&Raw)==PE_WAIT && Target.In.ADC.Low_Mask==8);
    CHECK(Target.ADC.Frame.Volt[3]<0 && Target.In.ADC.Bus_Sat_Mask==2 && Target.In.Dc_Bus_Volt_Valid_Mask==1);
    CHECK(!Target.RTE.Calls && Target.ADC.First.Sample==1 && !Target.Out.Gate_Req.is_Valid);

    CHECK(!Test_Standby_ADC(&Target,&Raw));
    Raw.IRQ_Time+=100;
    Raw.ADC[2]=4095;
    CHECK(F28335_Target_IO_Step(&Target,&Raw)==PE_OK && Target.Out.Flt==PE_F_SENSOR);
    CHECK(Target.In.Cur_Phs_Valid_Mask==0x37 && Target.In.ADC.Sat_Mask==8 && Target.RTE.Drive.Bad_Phs_Mask==8);
    CHECK(Target.Out.e_Mode==PE_FAILURE && !Target.Out.Gate_Req.is_Valid && Target.RTE.PWM.is_Inhibit_Cmd);
    CHECK(!Target.RTE.Drive.Cur_Phs_Flt[3].is_Release_OK && !Target.RTE.Drive.Cur_Phs_Flt[3].is_Confirm);
    CHECK(Target.ADC.First.Evt==Target.In.Evt && Target.ADC.First_Data.Raw[2]==4095);
    /* 正常就绪帧只改变一个通道，区分坏参考、超量程和负压。 */
    for (int i=0;i<5;++i) {
        Struct_F28335_Raw Raw_X=Test_Sample();
        CHECK(F28335_Target_Init(&Target,&Cfg)==PE_OK);
        if (i==0) { Raw_X.ADC[11]=Raw_X.ADC[10]; Raw_X.ADC[6]=4095; }
        if (i==1) Raw_X.ADC[6]=4096;
        if (i==2) Raw_X.ADC[6]=4;
        if (i==3) Raw_X.ADC[1]=20;
        if (i==4) Raw_X.ADC[1]=4000;
        CHECK(F28335_Target_IO_Step(&Target,&Raw_X)==PE_WAIT && !Target.RTE.is_Acquired);
        if (i<=2) CHECK(Target.In.ADC.Bus_Failed_Mask && Target.In.ADC.Bus_Sat_Mask==(i==0));
        if (i==3) CHECK(Target.In.ADC.Low_Mask==1);
        if (i==4) CHECK(Target.In.ADC.High_Mask==1);
        F28335_Target_Finish(&Target,0);
    }
    return 0;
}

/** @brief 同拍注入多路异常，再分步恢复数值和窗口证据，核对相别、恢复资格与重复样本拒绝。 */
int Test_ADC_Concurrent(void)
{
    Struct_F28335_Target Start;
    Struct_F28335_Raw Raw_R;
    CHECK(!Test_Standby_ADC(&Start,&Raw_R));
    Struct_F28335_Target Target=Start;
    /* 原码值不变也可完成下一次转换。只在实际取得并消费新样本时更新历史。 */
    /* 从已校零的待机快照准备切版，质量门只读取本拍原码。 */
    Struct_Param_Calib Param_Calib={1,1,1,true,PE_EDIT,0.25f,{{1,1,2,2}},0};
    CHECK(Param_Calib_Step(&Target.RTE,Param_Calib)==PE_IDLE);
    Param_Calib.e_Action=PE_APPLY; ++Param_Calib.ID;
    CHECK(Param_Calib_Step(&Target.RTE,Param_Calib)==PE_READY);
    /* 未收到命令不能充当明确禁用。原质量矩阵统一从显式禁用开始。 */
    Struct_F28335_Target Missing=Target;
    CHECK(F28335_Target_IO_Step(&Missing,&Raw_R)==PE_OK);
    F28335_Target_Finish(&Missing,0);
    CHECK(Missing.RTE.Param_Calib.e_Status==PE_DENIED && !Missing.In.Drive_Cmd.is_Valid);
    Target.Drive_Cmd_Ovrd.enb=true; /* 冷建后的本地使能为低 */
    for (int k=0;k<7;++k) {
        Struct_F28335_Target Trial=Target;
        Struct_F28335_Raw Raw_X=Raw_R;
        Raw_X.IRQ_Time+=100;
        if (k==1) Raw_X.ADC[11]=Raw_X.ADC[10];
        if (k==2) Raw_X.ADC[1]=4095;
        if (k==3) Raw_X.ADC[1]=40;
        if (k==4) Raw_X.ADC[1]=4000;
        if (k==5) Raw_X.ADC[1]=4096;
        if (k==6) Raw_X.ADC[6]=4;
        CHECK(F28335_Target_IO_Step(&Trial,&Raw_X)==PE_OK);
        F28335_Target_Finish(&Trial,0);
        CHECK(Trial.RTE.Param_Calib.e_Status==(k?PE_DENIED:PE_APPLIED));
        CHECK(Param_Active_Get(&Trial.RTE)->Ver==(k?1U:2U) && Trial.RTE.PWM.is_Inhibit_Cmd);
        if (!k) CHECK(Trial.RTE.Param_Calib.Applied_Evt==Trial.In.Evt && !Trial.Out.Flt);
    }
    Target=Start;
    Struct_F28335_Raw Same=Raw_R;
    Same.IRQ_Time+=100;
    CHECK(F28335_Target_IO_Step(&Target,&Same)==PE_OK && !Target.Out.Flt);
    CHECK(Target.Samples==Start.Samples+1U && Target.RTE.Drive.ADC_Sample==Target.Samples);
    CHECK(Target.RTE.Sample==Target.Samples && Target.ADC_Misses==Start.ADC_Misses);
    Target=Start;
    Struct_F28335_Raw Bad=Raw_R;
    Bad.IRQ_Time+=100;
    Bad.ADC[2]=4095; /* U 不可信 */
    Bad.ADC[1]+=1100; /* A 相有效，超过 18 A */
    CHECK(F28335_Target_IO_Step(&Target,&Bad)==PE_OK && Target.Out.e_Mode==PE_FAILURE);
    CHECK(Target.Out.Flt==(PE_F_SENSOR|PE_F_PHASE));
    CHECK(Target.RTE.Drive.Bad_Phs_Mask==8 && Target.RTE.Drive.Over_Phs_Mask==1 && !Target.Out.Gate_Req.is_Valid);
    CHECK(Target.RTE.Drive.Cur_Phs_Flt[0].is_Confirm && !Target.RTE.Drive.Cur_Phs_Flt[3].is_Confirm);
    CHECK(Target.ADC.First_Data.Raw[1]==Bad.ADC[1] && Target.ADC.First.Sat_Mask==8);
    CHECK(!Target.RTE.Drive.Cur_Phs_Flt[3].is_Release_OK && Target.RTE.PWM.is_Inhibit_Cmd);
    Struct_Drive_In In=Target.In;
    Struct_Window_State Window=PC_Window_Build(&In);
    Struct_Drive_Out Out;
    const uint32_t Calls=Target.RTE.Calls;
    CHECK(Drive_RTE_Step(&Target.RTE,&In,&Window,&Out)==PE_DUPLICATE && Target.RTE.Calls==Calls);
    CHECK(!Out.Gate_Req.is_Valid && Target.RTE.PWM.is_Inhibit_Cmd);

    /* 可信电流恢复到安全值，但 BSW 尚未给出 U 的窗口恢复证据。 */
    /* 数值取健康快照，身份和时标从已经消费的故障拍继续，不能重用故障拍样本。 */
    Struct_Drive_In Good=Start.In;
    Good.Evt=Target.In.Evt;
    Good.Sample=Target.In.Sample;
    Good.Now=Target.In.Now;
    Good.Time=Target.In.Time;
    for (int k=0;k<4;++k) {
        ++Good.Evt; ++Good.Sample;
        Good.Now+=100;
        Good.ADC.Evt=Good.Evt;
        Good.ADC.Sample=Good.Sample;
        Good.Time.Sample_Time[0]+=100;
        Good.Time.Sample_Time[1]+=100;
        Good.Time.Pos_Time+=100;
        Good.ADC.Time=Good.Time.Sample_Time[0];
        Good.ADC.Recovery_Mask=k ? 255U : 247U;
        Out=(Struct_Drive_Out){0};
        CHECK(Drive_Ctrl_Step(&Target.RTE.Drive,Param_Active_Get(&Target.RTE),&Good,false,&Out)==PE_OK);
        CHECK(!Out.Gate_Req.is_Permit && Out.e_Mode==PE_FAILURE);
        CHECK(Target.RTE.Drive.ADC_Sample==Good.Sample && Target.RTE.Drive.Motion.Time==Good.Time.Pos_Time);
        CHECK(Target.RTE.Drive.Cur_Phs_Flt[3].is_Release_OK==(k==3));
        CHECK(Target.RTE.Drive.Flt_Latched==(PE_F_PHASE|PE_F_SENSOR));
    }
    for (int j=0;j<7;++j) {
        Target=Start;
        In=Target.In;
        if (j==0) ++In.ADC.Evt;
        if (j==1) ++In.ADC.Sample;
        if (j==2) ++In.ADC.Inst;
        if (j==3) ++In.ADC.Time;
        if (j==4) ++In.ADC.Ver;
        if (j==5) In.ADC.Ver=0;
        if (j==6) { /* 同一个 ADC 样本号，只有事件号增长。 */
            ++In.Evt; ++In.ADC.Evt;
        }
        if (j!=6) Target.RTE.Drive.is_ADC_Seen=false;
        CHECK(Drive_Ctrl_Step(&Target.RTE.Drive,Param_Active_Get(&Target.RTE),&In,false,&Out)==PE_OK);
        CHECK((Out.Flt&(PE_F_FRAME|PE_F_SENSOR))==(PE_F_FRAME|PE_F_SENSOR));
        CHECK(Out.e_Mode==PE_FAILURE && !Out.Gate_Req.is_Valid && !Target.RTE.Drive.Cur_Phs_Flt[0].is_Release_OK);
    }
    Target=Start;
    Bad=Raw_R;
    Bad.IRQ_Time+=100;
    Bad.is_ADC_Ready=false;
    CHECK(F28335_Target_IO_Step(&Target,&Bad)==PE_OK && (Target.Out.Flt&PE_F_FRAME));
    CHECK(Target.RTE.PWM.is_Inhibit_Cmd && !Target.Out.Gate_Req.is_Valid && Target.Out.e_Mode==PE_FAILURE);
    CHECK(Target.ADC_Misses==Start.ADC_Misses+1U && Target.Samples==Start.Samples);
    CHECK(Target.RTE.Drive.ADC_Sample==Start.RTE.Drive.ADC_Sample);
    CHECK(Target.In.ADC.Reason==PE_ADC_MISSING && !Target.In.ADC.Received_Mask && !Target.ADC.Frame.Scale);
    CHECK(!Target.In.Sample && !Target.ADC.First_Data.Raw[1] && !Target.In.ADC.Sat_Mask);
    Bad.IRQ_Time+=100;
    Bad.is_ADC_Ready=true;
    CHECK(F28335_Target_IO_Step(&Target,&Bad)==PE_OK && Target.Out.e_Mode==PE_FAILURE);
    CHECK((Target.Out.Flt&PE_F_FRAME) && Target.RTE.PWM.is_Inhibit_Cmd);
    CHECK(Target.RTE.Drive.ADC_Sample==Start.Samples+1U && Target.ADC_Misses==Start.ADC_Misses+1U);
    CHECK(!Target.In.ADC.Reason && !Target.Out.Gate_Req.is_Valid && Target.ADC.First.Reason==PE_ADC_MISSING);
    Target=Start;
    Bad=Raw_R;
    Bad.IRQ_Time+=100;
    Bad.ADC[8]=4095;
    CHECK(F28335_Target_IO_Step(&Target,&Bad)==PE_OK && Target.Dc_Cur_Valid_Mask==1);
    CHECK(Target.In.ADC.Sat_Mask==128 && !Target.Out.Flt && Target.In.Cur_Phs_Valid_Mask==63);
    for (int k=0;k<3;++k) {
        Struct_Drive_State Copy=Start.RTE.Drive;
        In=Start.In;
        ++In.Evt; ++In.Sample; In.ADC.Evt=In.Evt; In.ADC.Sample=In.Sample;
        In.Time.Pos_Time+=100;
        if (k==0) In.Inst++;
        if (k==1) In.Time.Sample_Time[1]++;
        if (k==2) In.ADC.Reason=PE_ADC_REFERENCE;
        Out=(Struct_Drive_Out){0};
        CHECK(Drive_Ctrl_Step(&Copy,Param_Active_Get(&Start.RTE),&In,false,&Out)==PE_OK);
        CHECK(!Out.Gate_Req.is_Permit && Copy.Flt_Latched==Out.Flt);
        CHECK(Out.Flt&PE_F_SENSOR);
        if (k<2) CHECK((Out.Flt&PE_F_FRAME) && Copy.ADC_Sample==Start.RTE.Drive.ADC_Sample);
        else CHECK(Out.Flt&PE_F_BUS);
    }

    /* 工程帧已接纳后首次切原始采样，未绑定的版本不能直接沿用。 */
    const Struct_Drive_Cfg Cfg=Product_Cfg_Default();
    Struct_F28335_Target Mixed;
    CHECK(F28335_Target_Init(&Mixed,&Cfg)==PE_OK);
    Struct_Drive_In Ext=PC_Frame_Build(&Mixed.RTE,0,0,Test_Bus,3);
    CHECK(F28335_Target_PWM_Step(&Mixed,0,&Ext)==PE_OK && !Mixed.Out.Flt);
    Struct_F28335_Raw Raw=Raw_R;
    Raw.IRQ_Time=100;
    CHECK(F28335_Target_IO_Step(&Mixed,&Raw)==PE_OK && (Mixed.Out.Flt&PE_F_FRAME));
    CHECK(!Mixed.Out.Gate_Req.is_Valid && Mixed.RTE.Drive.ADC_Ver==0);
    /* 原始流中插入同版本、下一样本的帧。回到板级流时计数器会给出相同样本号。 */
    Mixed=Start;
    Raw=Raw_R;
    Raw.IRQ_Time+=100;
    Ext=PC_Frame_Build(&Mixed.RTE,Mixed.Entries,Raw.IRQ_Time,Test_Bus,3);
    Ext.Sample=Mixed.Samples+1;
    Ext.ADC=(Struct_ADC_Quality){.Inst=Ext.Inst,.Ver=Mixed.RTE.Drive.ADC_Ver,
        .Evt=Ext.Evt,.Sample=Ext.Sample,.Time=Raw.IRQ_Time,.Received_Mask=255,
        .Recovery_Mask=255,.is_Offs_Ready=true};
    Ext.Theta_Mech=Mixed.In.Theta_Mech;
    CHECK(F28335_Target_PWM_Step(&Mixed,Raw.IRQ_Time,&Ext)==PE_OK && !Mixed.Out.Flt);
    CHECK(Mixed.RTE.Drive.ADC_Sample==Ext.Sample);
    CHECK(F28335_Target_IO_Step(&Mixed,&Raw)==PE_OK && (Mixed.Out.Flt&PE_F_FRAME));
    CHECK(Mixed.Samples==Ext.Sample && !Mixed.Out.Gate_Req.is_Valid);
    return 0;
}
