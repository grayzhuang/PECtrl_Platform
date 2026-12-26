/* SPDX-License-Identifier: Apache-2.0 */
#include "Test_Common.h"
#include "PI_Reg.h"
#include <float.h>

static int pi_limits(void)
{
    float u, next;
    CHECK(pe_pi_step(2, 1, 0.5f, -3, 3, 0, &u, &next) == 1U);
    CHECK(u == 2 && next == 1);
    CHECK(pe_pi_step(4, 1, 0.5f, -3, 3, next, &u, &next) == 1U);
    CHECK(u == 3 && next == 1);
    CHECK(pe_pi_step(-4, 1, 0.5f, -3, 3, next, &u, &next) == 1U);
    CHECK(u == -3 && next == 1);
    CHECK(pe_pi_step(-1, 1, 0.5f, -3, 3, next, &u, &next) == 1U);
    CHECK(u == 0 && next == 0.5f);
    CHECK(pe_pi_step(1, 0, 10, 0, 1, 0.75f, &u, &next) == 1U);
    CHECK(u == 0.75f && next == 1);
    CHECK(pe_pi_step(-1, 0, 10, 0, 1, next, &u, &next) == 1U);
    CHECK(u == 1 && next == 0);
    return 0;
}

static int bad_inputs(void)
{
    float u = 1, next = 1;
    CHECK(pe_pi_step(1, 1, 1, 1, 1, 0, &u, &next) == 0U);
    CHECK(u == 0 && next == 0);
    CHECK(pe_pi_step(NAN, 1, 1, -1, 1, 0, &u, &next) == 0U);
    CHECK(pe_pi_step(1, -1, 1, -1, 1, 0, &u, &next) == 0U);
    CHECK(pe_pi_step(1, 1, INFINITY, -1, 1, 0, &u, &next) == 0U);
    CHECK(pe_pi_step(FLT_MAX, 2, 1, -1, 1, 0, &u, &next) == 0U);
    u = 7; next = 8;
    CHECK(pe_pi_step(1, 1, 1, -1, 1, 0, NULL, &next) == 0U);
    CHECK(pe_pi_step(1, 1, 1, -1, 1, 0, &u, &u) == 0U);
    CHECK(u == 7 && next == 8);
    CHECK(pe_pi_step(1, 1, 1, 2, -2, 0, &u, &next) == 0U && u == 0 && next == 0);
    CHECK(pe_pi_step(2, 1, FLT_MAX, -2, 2, 0, &u, &next) == 0U && u == 0 && next == 0);
    return 0;
}

int main(int argc, char **argv)
{
    if (argc != 2) return 2;
    if (strcmp(argv[1], "pi") == 0) return pi_limits();
    if (strcmp(argv[1], "invalid") == 0) return bad_inputs();
    return 2;
}
