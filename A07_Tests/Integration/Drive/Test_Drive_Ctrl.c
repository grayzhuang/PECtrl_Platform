/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file Test_Drive_Ctrl.c
 * @brief 整机集成测试的输入构造、启动验证与用例分派。
 */

#include "Test_Intf.h"
#include "Test_Drive_Internal.h"

const float Test_Bus[2] = {48,48};

/** @brief 用事件号同时生成时标与命令序号，前 3 拍禁用，从事件 3 起保持使能。 */
Struct_Drive_In Test_Frame(const Struct_Drive_RTE *RTE, uint32_t k)
{
    Struct_Drive_In In = PC_Frame_Build(RTE,k,k*100U,Test_Bus,3);
    In.Drive_Cmd.is_Enb = k >= 3;
    return In;
}

/** @brief 用入参副本配对装载号和时钟域，以六个可用通道执行整拍调度并透传返回值。 */
Enum_Status Test_Step(Struct_Drive_RTE *RTE, Struct_Drive_In In, Struct_Drive_Out *Out)
{
    const Struct_Window_State Window = PC_Window_Build(&In);
    return Drive_RTE_Step(RTE,&In,&Window,Out);
}

/**
 * @brief 逐拍确认事件 0～3 无调节、无有效请求，事件 3 进入运行并建立前拍反馈资格。
 *
 * 零初角工程量帧已给出自检和偏置许可。原码启动时刻由 pwm_raw_startup 核对。
 */
int Test_Startup(Struct_Drive_RTE *RTE, Struct_Drive_Out *Out, uint32_t Inst)
{
    const Struct_Drive_Cfg Cfg = Product_Cfg_Default();
    CHECK(Drive_RTE_Init(RTE,&Cfg,Inst,0,1)==PE_OK);
    for (uint32_t k=0; k<4; ++k) {
        CHECK(Test_Step(RTE,Test_Frame(RTE,k),Out)==PE_OK && !Out->Flt && !Out->is_Cur_Ctrl_Called);
        CHECK(!Out->Gate_Req.is_Valid && Out->Gate_Req.e_Gate==PE_GATE_OFF);
    }
    CHECK(Out->e_Mode==PE_RUN && RTE->Drive.Ctrl.Cur.is_Fbk_Pre_Valid);
    return 0;
}

/** @brief 按清单选择场景并返回首个失败结果。 */
int Test_Case_Step(const char *Case_Name)
{
    if (!strcmp(Case_Name, "bus_protection")) return Test_Bus_Protection();
    if (!strcmp(Case_Name, "trace")) return Test_Trace();
    if (!strcmp(Case_Name, "timing")) return Test_Timing();
    if (!strcmp(Case_Name, "motion_feedback")) return Test_Motion_Feedback();
    if (!strcmp(Case_Name, "pwm_permission")) return Test_PWM_Permission();
    if (!strcmp(Case_Name, "admission")) return Test_Admission() || Test_Reg_Rst();
    if (!strcmp(Case_Name, "commands")) return Test_Drive_Cmd();
    if (!strcmp(Case_Name, "electrical")) return Test_Elec();
    if (!strcmp(Case_Name, "speed")) return Test_Spd();
    if (!strcmp(Case_Name, "bootstrap")) return Test_Bootstrap();
    if (!strcmp(Case_Name, "calibration")) return Test_Param_Calib();
    if (!strcmp(Case_Name, "snapshot")) return Test_Snapshot();
    if (!strcmp(Case_Name, "isolation")) return Test_Isolation();
    if (!strcmp(Case_Name, "qualification")) return Test_Qualification();
    if (!strcmp(Case_Name, "publication")) return Test_Publication();
    if (!strcmp(Case_Name, "rate_update")) return Test_Rate_Update();
    if (!strcmp(Case_Name, "dynamic_limits")) return Test_Dynamic_Lim();
    return 2;
}
