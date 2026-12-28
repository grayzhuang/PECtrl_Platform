/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file StateZero.h
 * @brief 由 StateAudit.py 生成的运行组非零激活与退出清零断言。
 */

/**
 * @brief 确认退出前每个运行状态成员均已非零激活。
 *
 * @param[in]  State  即将退出运行的驱动状态
 *
 * @retval 0  全部运行成员已激活。
 * @retval 1  至少一项仍为零。
 */
static int Test_Run_State(const Struct_Drive_State *State)
{
    CHECK(State->Ctrl.Spd.Spd_Ramp != 0);
    CHECK(State->Ctrl.Spd.Integral != 0);
    CHECK(State->Ctrl.Spd.Trq_Cmd != 0);
    CHECK(State->Ctrl.Spd.Trq_Ramp != 0);
    CHECK(State->Ctrl.Spd.Evt != 0);
    CHECK(State->Ctrl.Spd.Time != 0);
    CHECK(State->Ctrl.Spd.is_Valid != 0);
    CHECK(State->Ctrl.Spd.is_Limited != 0);
    CHECK(State->Ctrl.Cur.Integral.X[0] != 0);
    CHECK(State->Ctrl.Cur.Integral.X[1] != 0);
    CHECK(State->Ctrl.Cur.Integral.X[2] != 0);
    CHECK(State->Ctrl.Cur.Integral.X[3] != 0);
    CHECK(State->Ctrl.Cur.is_Fbk_Pre_Valid != 0);
    CHECK(State->Ctrl.is_Cur_Cmd_Published != 0);
    return 0;
}

/**
 * @brief 检查退出后运行组所有成员是否归零。
 *
 * @param[in]  State  完成退出处理后的驱动状态
 *
 * @retval true   所有运行成员均为零。
 * @retval false  至少一项未清零。
 */
static bool Test_Stopped(const Struct_Drive_State *State)
{
    if (State->Ctrl.Spd.Spd_Ramp != 0) return false;
    if (State->Ctrl.Spd.Integral != 0) return false;
    if (State->Ctrl.Spd.Trq_Cmd != 0) return false;
    if (State->Ctrl.Spd.Trq_Ramp != 0) return false;
    if (State->Ctrl.Spd.Evt != 0) return false;
    if (State->Ctrl.Spd.Time != 0) return false;
    if (State->Ctrl.Spd.is_Valid != 0) return false;
    if (State->Ctrl.Spd.is_Limited != 0) return false;
    if (State->Ctrl.Cur.Integral.X[0] != 0) return false;
    if (State->Ctrl.Cur.Integral.X[1] != 0) return false;
    if (State->Ctrl.Cur.Integral.X[2] != 0) return false;
    if (State->Ctrl.Cur.Integral.X[3] != 0) return false;
    if (State->Ctrl.Cur.is_Fbk_Pre_Valid != 0) return false;
    if (State->Ctrl.is_Cur_Cmd_Published != 0) return false;
    return true;
}
