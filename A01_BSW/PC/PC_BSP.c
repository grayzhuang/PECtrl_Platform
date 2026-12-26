/* SPDX-License-Identifier: Apache-2.0 */
#include "PC_BSP.h"

PeSample pe_board_read(PeBoard *board)
{
    return board->sample;
}

void pe_board_write(PeBoard *board, PeOutput output)
{
    if (output.mode != PE_RUNNING) {
        output.command = 0.0f;
    }
    board->output = output;
}
