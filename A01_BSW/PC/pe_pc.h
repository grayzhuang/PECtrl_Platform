/* SPDX-License-Identifier: Apache-2.0 */
#ifndef PE_PC_H
#define PE_PC_H

#include "pe_board.h"

/* 仅用于 PC 回放。产品端可以提供另一份 pe_board.h 实现。 */
struct PeBoard {
    PeSample sample;
    PeOutput output;
};

#endif
