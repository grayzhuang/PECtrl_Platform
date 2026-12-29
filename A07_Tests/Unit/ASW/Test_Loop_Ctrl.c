/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file Test_Loop_Ctrl.c
 * @brief 单回路应用的使能、故障与恢复测试。
 */

#include "Test_Intf.h"
#include "Loop_Ctrl.h"
#include <float.h>

/** @brief 对照绑定实例和独立环的命令、积分与锁存，区分调用无效时的禁用和业务故障。 */
int Test_Case_Step(const char *Case_Name)
{
    if (strcmp(Case_Name, "adapter") != 0) return 2;
    Struct_Loop_Ctrl ASW_A;
    Struct_Loop_Out Out;
    Struct_Loop_State Loop_B = {0};
    Struct_Loop_Cfg Cfg = {1,0.25f,-3,3};
    CHECK(Loop_Ctrl_Init(&ASW_A,&Cfg)==PE_OK);
    for (int k=0; k<12; ++k) {
        const Struct_Sample In = {k<5?2.0f:-1.0f,0,true,k!=8,k==6,k==8};
        const Struct_Loop_Out Direct = Loop_Step(&Loop_B,&Cfg,In);
        CHECK(Loop_Ctrl_Step(&ASW_A,&In,&Out)==PE_OK);
        CHECK(Out.e_Mode==Direct.e_Mode && Out.Cmd==Direct.Cmd);
        CHECK(ASW_A.Loop.Integral==Loop_B.Integral && ASW_A.Loop.is_Flt_Latched==Loop_B.is_Flt_Latched);
    }
    CHECK(Loop_Ctrl_Step(NULL,NULL,&Out)==PE_INVALID && Out.e_Mode==PE_DISABLED);
    CHECK(Loop_Ctrl_Step(&ASW_A,NULL,NULL)==PE_INVALID);
    CHECK(Loop_Ctrl_Step(&ASW_A,NULL,&Out)==PE_INVALID && Out.Cmd==0);
    Struct_Sample Sample = {.is_Valid=true,.is_Enb=true,.Ref=FLT_MAX,.Fbk=-FLT_MAX};
    CHECK(Loop_Ctrl_Step(&ASW_A,&Sample,&Out)==PE_OK && Out.e_Mode==PE_FAULT && Out.Cmd==0);
    CHECK(Loop_Ctrl_Init(NULL,&Cfg)==PE_INVALID && Loop_Ctrl_Init(&ASW_A,NULL)==PE_INVALID);
    const Struct_Loop_Cfg Bad[] = {{NAN,1,-1,1},{1,NAN,-1,1},{1,-1,-1,1},
                            {1,1,NAN,1},{1,1,-1,NAN},{1,1,1,1}};
    for (unsigned i=0;i<sizeof Bad/sizeof *Bad;++i)
        CHECK(Loop_Ctrl_Init(&ASW_A,&Bad[i])==PE_INVALID && !ASW_A.is_Init);
    Cfg.Kp = -1;
    CHECK(Loop_Ctrl_Init(&ASW_A,&Cfg)==PE_INVALID);
    CHECK(Loop_Ctrl_Step(&ASW_A,NULL,&Out)==PE_INVALID && Out.e_Mode==PE_DISABLED);
    return 0;
}
