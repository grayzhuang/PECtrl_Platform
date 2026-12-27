/* SPDX-License-Identifier: Apache-2.0 */
/* StateAudit.py 从运行组声明展开。仅用于非零激活和退出断言。 */
static int check_running(const PeDrive *s)
{
    CHECK(s->control.speed.ramp != 0);
    CHECK(s->control.speed.integral != 0);
    CHECK(s->control.speed.torque != 0);
    CHECK(s->control.speed.torque_ramp != 0);
    CHECK(s->control.speed.event != 0);
    CHECK(s->control.speed.time_us != 0);
    CHECK(s->control.speed.valid != 0);
    CHECK(s->control.speed.limited != 0);
    CHECK(s->control.current.integral.x[0] != 0);
    CHECK(s->control.current.integral.x[1] != 0);
    CHECK(s->control.current.integral.x[2] != 0);
    CHECK(s->control.current.integral.x[3] != 0);
    CHECK(s->control.current.previous != 0);
    CHECK(s->control.published != 0);
    return 0;
}

static bool stopped(const PeDrive *s)
{
    if (s->control.speed.ramp != 0) return false;
    if (s->control.speed.integral != 0) return false;
    if (s->control.speed.torque != 0) return false;
    if (s->control.speed.torque_ramp != 0) return false;
    if (s->control.speed.event != 0) return false;
    if (s->control.speed.time_us != 0) return false;
    if (s->control.speed.valid != 0) return false;
    if (s->control.speed.limited != 0) return false;
    if (s->control.current.integral.x[0] != 0) return false;
    if (s->control.current.integral.x[1] != 0) return false;
    if (s->control.current.integral.x[2] != 0) return false;
    if (s->control.current.integral.x[3] != 0) return false;
    if (s->control.current.previous != 0) return false;
    if (s->control.published != 0) return false;
    return true;
}
