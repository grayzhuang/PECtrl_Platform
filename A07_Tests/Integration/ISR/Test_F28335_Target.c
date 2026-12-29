/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file Test_F28335_Target.c
 * @brief F28335 产品层的时钟、事件派发和跳闸处理测试。
 *
 * @note 无参 int 检查函数以 0 表示通过，非零表示失败。
 */

#include <string.h>
#include "F28335_Target.h"
#include "Drive_PC.h"
#include "BSW_Service_Internal.h"
#include "Test_Intf.h"

static const float Test_Bus[2] = {48,48};

/** @brief 核对目标时基与周期计数的边界。 */
static int Test_Clk_Lim(void)
{
    Struct_F28335_Target Target;
    Struct_Drive_Cfg Cfg = Product_Cfg_Default();
    CHECK(F28335_Target_Init(&Target, &Cfg) == PE_OK && Target.TBPRD == 7500 && Target.RTE.PWM.Top == Target.TBPRD);
    Cfg.PWM_Period = 873;
    Cfg.Cmd_Time = 10000;
    CHECK(F28335_Target_Init(&Target, &Cfg) == PE_OK && Target.TBPRD == 65475U);
    CHECK(Target.RTE.PWM.Lim.Low[0]==6548 && Target.RTE.PWM.Lim.High[0]==58927);
    Cfg.PWM_Period = 874;
    CHECK(F28335_Target_Init(&Target, &Cfg) == PE_INVALID && !Target.RTE.is_Init && Target.TBPRD == 0);
    CHECK(Target.RTE.PWM.is_Inhibit_Cmd && Target.RTE.Drive.Flt_Latched == PE_F_CONFIG);
    CHECK(F28335_Target_PWM_Step(&Target, 0, NULL) == PE_INVALID && !Target.Entries);
    Cfg.PWM_Period = UINT32_MAX;
    CHECK(F28335_Target_Init(&Target, &Cfg) == PE_INVALID);
    Cfg.PWM_Period = 0;
    CHECK(F28335_Target_Init(&Target, &Cfg) == PE_INVALID);
    CHECK(F28335_Target_Init(NULL,&Cfg)==PE_INVALID);
    CHECK(F28335_Target_Init(&Target,NULL)==PE_INVALID && Target.RTE.PWM.is_Inhibit_Cmd);
    Cfg=Product_Cfg_Default(); Cfg.Startup_Timeout=180000;
    CHECK(F28335_Target_Init(&Target,&Cfg)==PE_OK && Param_Active_Get(&Target.RTE)->Cfg.Startup_Timeout==180000);
    CHECK(F28335_Target_PWM_Step(NULL,0,NULL)==PE_INVALID);
    CHECK(F28335_Target_IO_Step(&Target,NULL)==PE_INVALID);
    return 0;
}

/**
 * @brief 检查不同 PWM 周期下的目标配置与时标。
 *
 * 同一窄区间在两种计数周期下恰有一方可用，防止按默认周期提前判空。
 */
static int Test_PWM_Periods(void)
{
    Struct_F28335_Target Target;
    Struct_Drive_RTE RTE;
    Struct_Drive_Cfg Cfg=Product_Cfg_Default();
    for (int j=0; j<2; ++j) {
        Cfg=Product_Cfg_Default();
        Cfg.Bridge[j].Duty=(Struct_Range){0.10013f,0.10014f};
        CHECK(F28335_Target_Init(&Target,&Cfg)==PE_OK && Target.TBPRD==7500);
        CHECK(Target.RTE.PWM.Lim.Low[j]==751 && Target.RTE.PWM.Lim.High[j]==751);
        CHECK(Drive_RTE_Init(&RTE,&Cfg,2,0,1)==PE_INVALID && !RTE.is_Init);
        CHECK(RTE.Drive.Flt_Latched==PE_F_CONFIG && RTE.PWM.is_Inhibit_Cmd && !RTE.Drive.Param.is_Valid);
        Cfg.Bridge[j].Duty=(Struct_Range){0.1001f,0.10011f};
        CHECK(Drive_RTE_Init(&RTE,&Cfg,2,0,1)==PE_OK && RTE.PWM.Top==10000);
        CHECK(RTE.PWM.Lim.Low[j]==1001 && RTE.PWM.Lim.High[j]==1001);
        CHECK(F28335_Target_Init(&Target,&Cfg)==PE_INVALID && !Target.RTE.is_Init && !Target.TBPRD);
        CHECK(Target.RTE.Drive.Flt_Latched==PE_F_CONFIG &&
              Target.RTE.PWM.is_Inhibit_Cmd && !Target.RTE.Drive.Param.is_Valid);
        CHECK(RTE.PWM.Lim.Low[j]==1001 && RTE.PWM.Lim.High[j]==1001);
    }
    Cfg=Product_Cfg_Default();
    Cfg.Bridge[0].Duty=(Struct_Range){0.2f,0.8f};
    CHECK(Drive_RTE_Init(&RTE,&Cfg,2,0,1)==PE_OK);
    Cfg.Bridge[0].Duty=Cfg.Bridge[1].Duty;
    Cfg.Bridge[1].Duty=(Struct_Range){0.2f,0.8f};
    CHECK(F28335_Target_Init(&Target,&Cfg)==PE_OK);
    CHECK(Target.RTE.PWM.Lim.Low[0]==750 && Target.RTE.PWM.Lim.Low[1]==1500);
    CHECK(RTE.PWM.Lim.Low[0]==2000 && RTE.PWM.Lim.Low[1]==1000);
    Struct_Phs Phs={{0.5f,0.5f,0.5f,0.5f,0.5f,0.5f}};
    PWM_Cmp_Prepared_Step(&Phs,&Target.RTE.PWM);
    PWM_Cmp_Prepared_Step(&Phs,&RTE.PWM);
    CHECK(Target.RTE.PWM.Cmp[0]==3750 && RTE.PWM.Cmp[0]==5000);
    Phs.X[0]=0.2f;
    PWM_Cmp_Prepared_Step(&Phs,&RTE.PWM);
    Phs.X[0]=0.125f;
    PWM_Cmp_Prepared_Step(&Phs,&Target.RTE.PWM);
    CHECK(Target.RTE.PWM.Cmp[0]==938 && RTE.PWM.Cmp[0]==2000);
    Phs.X[0]=0.5f;
    Phs.X[5]=0.2f;
    PWM_Cmp_Prepared_Step(&Phs,&Target.RTE.PWM);
    Phs.X[5]=0.125f;
    CHECK(Target.RTE.PWM.Cmp[5]==1500);
    PWM_Cmp_Prepared_Step(&Phs,&RTE.PWM);
    Cfg.PWM_Period=200;
    CHECK(F28335_Target_Init(&Target,&Cfg)==PE_OK && Target.TBPRD==15000);
    CHECK(Target.RTE.PWM.Lim.Low[1]==3000 && RTE.PWM.Lim.Low[1]==1000);
    CHECK(RTE.PWM.Cmp[5]==1250 && RTE.PWM.Top==10000);
    /* 板级只允许内部计数。通用实例的完整区间不受影响。 */
    Cfg=Product_Cfg_Default();
    Cfg.Bridge[0].Duty=Cfg.Bridge[1].Duty=(Struct_Range){0,1};
    CHECK(F28335_Target_Init(&Target,&Cfg)==PE_OK && Drive_RTE_Init(&RTE,&Cfg,2,0,1)==PE_OK);
    Struct_Actuation Req_A={.is_Valid=true,.is_Permit=true,.e_Gate=PE_GATE_PWM,.Duty={{-1,0,0.5f,0.5f,1,2}}};
    CHECK(PWM_Cmp_Step(&Req_A,Cfg.Bridge,RTE.PWM.Top,RTE.PWM.Cmp));
    CHECK(RTE.PWM.Cmp[0]==0 && RTE.PWM.Cmp[5]==10000);
    Phs=(Struct_Phs){{0,0,0.5f,0.5f,1,1}};
    PWM_Cmp_Prepared_Step(&Phs,&Target.RTE.PWM);
    PWM_Cmp_Prepared_Step(&Phs,&RTE.PWM);
    const uint16_t Board[6]={1,1,3750,3750,7499,7499};
    const uint16_t Full[6]={0,0,5000,5000,10000,10000};
    CHECK(!memcmp(Board,Target.RTE.PWM.Cmp,sizeof Board));
    CHECK(!memcmp(Full,RTE.PWM.Cmp,sizeof Full));
    for (int j=0; j<2; ++j) {
        Cfg.Bridge[j].Duty=j ? (Struct_Range){0.99995f,1} : (Struct_Range){0,0.00005f};
        CHECK(F28335_Target_Init(&Target,&Cfg)==PE_INVALID && !Target.TBPRD && !Target.RTE.is_Init);
        CHECK(Target.RTE.Drive.Flt_Latched==PE_F_CONFIG &&
              Target.RTE.PWM.is_Inhibit_Cmd && !Target.RTE.Drive.Param.is_Valid);
        Cfg.Bridge[j].Duty=(Struct_Range){0,1};
    }
    return 0;
}

/** @brief 核对等待期间的跳闸处理和退出复核。 */
static int Test_Wait_And_Trip(void)
{
    Struct_F28335_Target Target;
    const Struct_Drive_Cfg Cfg = Product_Cfg_Default();
    CHECK(F28335_Target_Init(&Target, &Cfg) == PE_OK);
    for (uint32_t Now = 0; Now < 5000; Now += 100) {
        CHECK(F28335_Target_PWM_Step(&Target, Now, NULL) == PE_WAIT);
        CHECK(Target.Out.is_Waiting && Target.RTE.PWM.is_Inhibit_Cmd && !Target.RTE.Calls && !Target.is_Busy);
    }
    CHECK(F28335_Target_PWM_Step(&Target, 5000, NULL) == PE_REJECTED);
    CHECK(Target.Entries == 51 && !Target.Completed && Target.Out.Flt == PE_F_FRAME);
    CHECK(Target.RTE.Drive.First_Evt == 50 && !Target.RTE.Calls && Target.RTE.PWM.is_Inhibit_Cmd);
    /* 同样的完整禁用帧，到达期限当拍先判超时。 */
    for (uint32_t Now = 4999; Now <= 5001; ++Now) {
        CHECK(F28335_Target_Init(&Target, &Cfg) == PE_OK);
        Struct_Drive_In First = PC_Frame_Build(&Target.RTE, 0, Now,Test_Bus,3);
        const bool is_Early = Now < 5000;
        CHECK(F28335_Target_PWM_Step(&Target, Now, &First) == (is_Early ? PE_OK : PE_REJECTED));
        CHECK(Target.RTE.Calls == (is_Early ? 1U : 0U) && Target.RTE.PWM.is_Inhibit_Cmd);
        CHECK(Target.Out.Flt == (is_Early ? 0U : PE_F_FRAME));
    }
    CHECK(F28335_Target_Init(&Target, &Cfg) == PE_OK);
    Struct_Drive_In In = {.Inst = 1, .Ver = 1, .is_Service_Released = true, .Trip_Bridge_Mask = 2};
    CHECK(F28335_Target_PWM_Step(&Target, 0, &In) == PE_REJECTED);
    CHECK(Target.Out.Flt == PE_F_TRIP && !Target.RTE.Calls && !Target.is_Busy);
    CHECK(F28335_Target_Init(&Target, &Cfg) == PE_OK);
    In = PC_Frame_Build(&Target.RTE, 0, 0,Test_Bus,3);
    In.Ver++;
    CHECK(F28335_Target_PWM_Step(&Target, 0, &In) == PE_REJECTED);
    CHECK(Target.Out.Flt == PE_F_FRAME && !Target.RTE.Calls);
    return 0;
}

/** @brief 预置外层事件和有效请求，核对重入只增加入口与重入计数，再检查新事件的样本连续性。 */
static int Test_Dispatch(void)
{
    Struct_F28335_Target Target;
    const Struct_Drive_Cfg Cfg = Product_Cfg_Default();
    CHECK(F28335_Target_Init(&Target, &Cfg) == PE_OK);
    Target.is_Busy = true;
    Target.In.Evt = 17;
    Target.Out.Gate_Req.Evt = 17;
    Target.Out.Gate_Req.is_Valid = true;
    CHECK(F28335_Target_PWM_Step(&Target, 0, NULL) == PE_REJECTED);
    CHECK(Target.is_Busy && Target.Entries == 1 && Target.Reentries == 1 && !Target.RTE.Calls);
    CHECK(Target.In.Evt == 17 && Target.Out.Gate_Req.Evt == 17 && Target.Out.Gate_Req.is_Valid);
    CHECK(F28335_Target_Init(&Target, &Cfg) == PE_OK);
    for (uint32_t k = 0; k <= 4; ++k) {
        Struct_Drive_In In = PC_Frame_Build(&Target.RTE, k, k*100,Test_Bus,3);
        In.Drive_Cmd.is_Enb = k >= 3;
        CHECK(F28335_Target_PWM_Step(&Target, k*100, &In) == PE_OK);
        CHECK(Target.Entries == k+1 && Target.Completed == k+1 && Target.RTE.Calls == k+1 && !Target.is_Busy);
        CHECK(Target.RTE.PWM.is_Inhibit_Cmd==(k<4) && !Target.Out.Flt);
        CHECK(Target.Out.Gate_Req.is_Permit==(k==4));
    }
    CHECK(Target.Out.e_Mode==PE_RUN && !Target.RTE.Drive.First_Cause);
    const uint16_t Expected[6]={3750,4021,3479,3984,3984,3516};
    CHECK(!memcmp(Target.RTE.PWM.Cmp,Expected,sizeof Expected));
    /* 外部样本号独立于事件号。新事件重放或跳号时，整拍和分段入口均须锁存。 */
    for (uint32_t Sample = 4; Sample <= 6; Sample += 2) {
        Struct_F28335_Target Run = Target;
        Struct_Drive_In In = PC_Frame_Build(&Run.RTE, 5, 500,Test_Bus,3);
        In.Drive_Cmd.is_Enb = true;
        In.Sample = Sample;
        CHECK(F28335_Target_PWM_Step(&Run, 500, &In) == PE_OK);
        CHECK(Run.Out.Flt == PE_F_FRAME && Run.Out.e_Mode == PE_FAILURE);
        CHECK(Run.RTE.PWM.is_Inhibit_Cmd && !Run.Out.Gate_Req.is_Valid && !Run.RTE.Drive.Ctrl.Cur.Integral.X[1]);
        Struct_Drive_RTE Split = Target.RTE;
        Struct_Drive_In Prepared;
        Struct_Drive_Out Out;
        const Struct_Window_State Window = PC_Window_Build(&In);
        CHECK(Drive_RTE_Begin(&Split, &In, &Window, &Out, &Prepared) == PE_OK);
        CHECK(Split.Drive.Flt_Latched == PE_F_FRAME && Split.PWM.is_Inhibit_Cmd);
    }
    /* 通过外部首帧建立回绕前的历史。电流帧龄达到一个周期时才过期。 */
    for (uint32_t Age = 99; Age <= 100; ++Age) {
        CHECK(F28335_Target_Init(&Target, &Cfg) == PE_OK);
        Struct_Drive_In In = PC_Frame_Build(&Target.RTE, 0, 0,Test_Bus,3);
        In.Sample = UINT32_MAX;
        CHECK(F28335_Target_PWM_Step(&Target, 0, &In) == PE_OK && !Target.Out.Flt);
        In = PC_Frame_Build(&Target.RTE, 1, 100,Test_Bus,3);
        In.Sample = 0;
        In.Time.Sample_Time[1] -= Age;
        CHECK(F28335_Target_PWM_Step(&Target, 100, &In) == PE_OK);
        CHECK(Target.Out.Flt == (Age == 100 ? PE_F_FRAME : 0U));
    }
    /* 先交入带非零服务和命令字段的外部无效帧，再切到缺测原码。 */
    CHECK(F28335_Target_Init(&Target,&Cfg)==PE_OK);
    Struct_Drive_In Seed=PC_Frame_Build(&Target.RTE,0,0,Test_Bus,3);
    Seed.is_Present=false;
    Seed.ADC.Low_Mask=Seed.ADC.Bus_Failed_Mask=Seed.ADC.Sat_Mask=7;
    Seed.Drive_Cmd.is_Rst=Seed.Drive_Cmd.is_Direct_Authorized=Seed.is_Rst_Authorized=true;
    Seed.Drive_Cmd.Direct.Dx=Seed.Drive_Cmd.Direct.Qx=1;
    Seed.Theta_Mech=1;
    CHECK(F28335_Target_PWM_Step(&Target,0,&Seed)==PE_WAIT);
    Struct_F28335_Raw Raw={.is_PWM_Inhibited=true,.IRQ_Time=100,.e_Pos_Status=PE_RDC_TIMEOUT};
    CHECK(F28335_Target_IO_Step(&Target,&Raw)==PE_REJECTED);
    CHECK(!Target.In.is_Pos_Valid && !Target.In.Theta_Mech && !Target.In.is_Present && !Target.In.Sample);
    CHECK(!Target.In.ADC.Low_Mask && !Target.In.ADC.Bus_Failed_Mask && !Target.In.ADC.Sat_Mask);
    CHECK(!Target.In.Drive_Cmd.is_Rst && !Target.In.Drive_Cmd.is_Direct_Authorized && !Target.In.is_Rst_Authorized);
    CHECK(!Target.In.Drive_Cmd.Direct.Dx && !Target.In.Drive_Cmd.Direct.Qx && !Target.In.Drive_Cmd.Target);
    CHECK(Target.In.is_Service_Released && !Target.In.Drive_Cmd.Owner && !Target.In.Drive_Cmd.is_Enb);
    CHECK(!Target.In.Drive_Cmd.is_Valid && Target.In.e_Cmd_Input==PE_INPUT_CAN && !Target.In.is_Drive_Cmd_New);
    CHECK(F28335_Target_PWM_Step(&Target,200,NULL)==PE_REJECTED);
    CHECK(Target.In.Now==200 && !Target.In.Drive_Cmd.is_Valid && !Target.In.ADC.Reason);
    return 0;
}

/** @brief 检查目标实例的时钟、整拍派发及异常退出。 */
int Test_Case_Step(const char *Case_Name)
{
    if (strcmp(Case_Name, "f28335_dispatch") != 0) return 2;
    CHECK(!Test_Clk_Lim());
    CHECK(!Test_PWM_Periods());
    CHECK(!Test_Wait_And_Trip());
    CHECK(!Test_Dispatch());
    return 0;
}
