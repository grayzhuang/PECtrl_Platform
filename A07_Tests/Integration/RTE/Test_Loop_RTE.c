/* SPDX-License-Identifier: Apache-2.0 */
#include "Test_Common.h"
#include "PC_BSP.h"
#include "Loop_RTE.h"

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
    board.sample.reference = NAN;
    pe_tick(&board,&loop,&config);
    CHECK(board.output.mode==PE_FAULT && !loop.integral && !board.output.command);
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

int main(int argc, char **argv)
{
    if (argc != 2) return 2;
    if (strcmp(argv[1], "lifecycle") == 0) return lifecycle();
    if (strcmp(argv[1], "independent") == 0) return two_channels();
    return 2;
}
