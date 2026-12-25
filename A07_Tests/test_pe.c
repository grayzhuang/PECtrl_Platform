/* SPDX-License-Identifier: Apache-2.0 */
#include "pe_pi.h"
#include "pe_pc.h"
#include "pe_rte.h"
#include <float.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

/* Release 构建也要保留检查。 */
#define CHECK(expr) do { if (!(expr)) { \
    fprintf(stderr, "check failed at line %d: %s\n", __LINE__, #expr); \
    return 1; \
} } while (0)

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
    CHECK(pe_pi_step(1, 1, 1, -1, 1, 0, NULL, &next) == 0U);
    CHECK(pe_pi_step(1, 1, 1, -1, 1, 0, &u, &u) == 0U);
    return 0;
}

static int lifecycle(void)
{
    PeBoard board = {0};
    PeLoop loop = {0};
    const PeConfig config = {1, 0.5f, -5, 5};
    board.sample.valid = true;
    board.sample.reference = 2;
    pe_tick(&board, &loop, &config);
    CHECK(board.output.mode == PE_DISABLED && board.output.command == 0);
    board.sample.enable = true;
    pe_tick(&board, &loop, &config);
    CHECK(board.output.mode == PE_RUNNING && loop.integral == 1);
    board.sample.trip = true;
    pe_tick(&board, &loop, &config);
    CHECK(board.output.mode == PE_FAULT && board.output.command == 0 && loop.integral == 0);
    board.sample.reset = true;
    board.sample.enable = false;
    pe_tick(&board, &loop, &config);
    CHECK(loop.fault_latched);
    board.sample.trip = false;
    board.sample.enable = true;
    pe_tick(&board, &loop, &config);
    CHECK(loop.fault_latched);
    board.sample.enable = false;
    pe_tick(&board, &loop, &config);
    CHECK(!loop.fault_latched && board.output.mode == PE_DISABLED);
    board.sample.reset = false;
    board.sample.enable = true;
    pe_tick(&board, &loop, &config);
    CHECK(board.output.command == 2);
    board.sample.valid = false;
    pe_tick(&board, &loop, &config);
    CHECK(board.output.mode == PE_FAULT && board.output.command == 0);
    board.sample.valid = true;
    pe_tick(&board, &loop, &config);
    CHECK(board.output.mode == PE_FAULT);
    return 0;
}

static int two_channels(void)
{
    PeBoard a = {0}, b = {0};
    PeLoop x = {0}, y = {0};
    const PeConfig config = {0, 0.5f, -5, 5};
    a.sample.enable = a.sample.valid = true;
    b.sample.enable = b.sample.valid = true;
    a.sample.reference = 1;
    b.sample.reference = -2;
    for (int i = 0; i < 3; ++i) {
        pe_tick(&a, &x, &config);
        pe_tick(&b, &y, &config);
    }
    CHECK(a.output.command == 1 && b.output.command == -2);
    a.sample.feedback = NAN;
    pe_tick(&a, &x, &config);
    pe_tick(&b, &y, &config);
    CHECK(x.fault_latched && !y.fault_latched && b.output.command == -3);
    return 0;
}

static int adapter(void)
{
    PeAsw a;
    PeOutput o;
    PeLoop b = {0};
    PeConfig c = {1,0.25f,-3,3};
    CHECK(pe_asw_init(&a,&c)==PE_OK);
    for (int k=0; k<12; ++k) {
        const PeSample in = {k<5?2.0f:-1.0f,0,true,k!=8,k==6,k==8};
        const PeOutput direct = pe_loop_step(&b,&c,in);
        CHECK(pe_asw_fast_step(&a,&in,&o)==PE_OK);
        CHECK(o.mode==direct.mode && o.command==direct.command);
        CHECK(a.loop.integral==b.integral && a.loop.fault_latched==b.fault_latched);
    }
    c.kp = -1;
    CHECK(pe_asw_init(&a,&c)==PE_INVALID);
    CHECK(pe_asw_fast_step(&a,NULL,&o)==PE_INVALID && o.mode==PE_DISABLED);
    return 0;
}

int main(int argc, char **argv)
{
    if (argc != 2) return 2;
    if (strcmp(argv[1], "adapter") == 0) return adapter();
    if (strcmp(argv[1], "pi") == 0) return pi_limits();
    if (strcmp(argv[1], "invalid") == 0) return bad_inputs();
    if (strcmp(argv[1], "lifecycle") == 0) return lifecycle();
    if (strcmp(argv[1], "independent") == 0) return two_channels();
    return 2;
}
