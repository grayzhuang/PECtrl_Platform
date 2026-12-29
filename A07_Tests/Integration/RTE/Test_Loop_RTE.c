/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file Test_Loop_RTE.c
 * @brief 单回路生命周期及双通道调度隔离测试。
 *
 * @note 无参 int 检查函数以 0 表示通过，非零表示失败。
 */

#include "Test_Intf.h"
#include "PC_BSP.h"
#include "Loop_RTE.h"

/** @brief 从非零积分触发故障，核对输出清零、保持锁存以及禁用复位后的重新启动。 */
static int Test_Lifecycle(void)
{
    Struct_Board Board = {0};
    Struct_Loop_State Loop = {0};
    const Struct_Loop_Cfg Cfg = {1, 0.5f, -5, 5};
    Board.Sample.is_Valid = true;
    Board.Sample.Ref = 2;
    Loop_RTE_Step(&Board, &Loop, &Cfg);
    CHECK(Board.Out.e_Mode == PE_DISABLED && Board.Out.Cmd == 0);
    Board.Sample.is_Enb = true;
    Loop_RTE_Step(&Board, &Loop, &Cfg);
    CHECK(Board.Out.e_Mode == PE_RUNNING && Loop.Integral == 1);
    Board.Sample.is_Trip = true;
    Loop_RTE_Step(&Board, &Loop, &Cfg);
    CHECK(Board.Out.e_Mode == PE_FAULT && Board.Out.Cmd == 0 && Loop.Integral == 0);
    Board.Sample.is_Rst = true;
    Board.Sample.is_Enb = false;
    Loop_RTE_Step(&Board, &Loop, &Cfg);
    CHECK(Loop.is_Flt_Latched);
    Board.Sample.is_Trip = false;
    Board.Sample.is_Enb = true;
    Loop_RTE_Step(&Board, &Loop, &Cfg);
    CHECK(Loop.is_Flt_Latched);
    Board.Sample.is_Enb = false;
    Loop_RTE_Step(&Board, &Loop, &Cfg);
    CHECK(!Loop.is_Flt_Latched && Board.Out.e_Mode == PE_DISABLED);
    Board.Sample.is_Rst = false;
    Board.Sample.is_Enb = true;
    Loop_RTE_Step(&Board, &Loop, &Cfg);
    CHECK(Board.Out.Cmd == 2);
    Board.Sample.is_Valid = false;
    Loop_RTE_Step(&Board, &Loop, &Cfg);
    CHECK(Board.Out.e_Mode == PE_FAULT && Board.Out.Cmd == 0);
    Board.Sample.is_Valid = true;
    Loop_RTE_Step(&Board, &Loop, &Cfg);
    CHECK(Board.Out.e_Mode == PE_FAULT);
    Board.Sample.Ref = NAN;
    Loop_RTE_Step(&Board,&Loop,&Cfg);
    CHECK(Board.Out.e_Mode==PE_FAULT && !Loop.Integral && !Board.Out.Cmd);
    return 0;
}

/** @brief 给两路施加相反方向的误差，再使一路故障，核对另一通道继续按自身积分输出。 */
static int Test_Two_Ch(void)
{
    Struct_Board Board_A = {0}, Board_B = {0};
    Struct_Loop_State Loop_X = {0}, Loop_Y = {0};
    const Struct_Loop_Cfg Cfg = {0, 0.5f, -5, 5};
    Board_A.Sample.is_Enb = Board_A.Sample.is_Valid = true;
    Board_B.Sample.is_Enb = Board_B.Sample.is_Valid = true;
    Board_A.Sample.Ref = 1;
    Board_B.Sample.Ref = -2;
    for (int i = 0; i < 3; ++i) {
        Loop_RTE_Step(&Board_A, &Loop_X, &Cfg);
        Loop_RTE_Step(&Board_B, &Loop_Y, &Cfg);
    }
    CHECK(Board_A.Out.Cmd == 1 && Board_B.Out.Cmd == -2);
    Board_A.Sample.Fbk = NAN;
    Loop_RTE_Step(&Board_A, &Loop_X, &Cfg);
    Loop_RTE_Step(&Board_B, &Loop_Y, &Cfg);
    CHECK(Loop_X.is_Flt_Latched && !Loop_Y.is_Flt_Latched && Board_B.Out.Cmd == -3);
    return 0;
}

/** @brief 按用例名执行单回路生命周期及双通道调度隔离测试。 */
int Test_Case_Step(const char *Case_Name)
{
    if (strcmp(Case_Name, "lifecycle") == 0) return Test_Lifecycle();
    if (strcmp(Case_Name, "independent") == 0) return Test_Two_Ch();
    return 2;
}
