/* SPDX-License-Identifier: Apache-2.0 */
/* StateAudit.py 从运行组声明展开。仅用于非零激活和退出断言。 */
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
