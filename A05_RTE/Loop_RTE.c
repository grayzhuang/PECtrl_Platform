/* SPDX-License-Identifier: Apache-2.0 */
#include "Loop_RTE.h"

void pe_tick(PeBoard *board, PeLoop *loop, const PeConfig *config)
{
    const PeSample sample = pe_board_read(board);
    const PeOutput output = pe_loop_step(loop, config, sample);
    pe_board_write(board, output);
}
