/* SPDX-License-Identifier: Apache-2.0 */
#ifndef PC_BSP_H
#define PC_BSP_H

#include "BSP_Intf.h"

/* 仅用于 PC 回放。产品端可以提供另一份 BSP_Intf.h 实现。 */
struct PeBoard {
    PeSample sample;
    PeOutput output;
};

#endif
