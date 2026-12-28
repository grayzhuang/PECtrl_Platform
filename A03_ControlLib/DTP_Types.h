/* SPDX-License-Identifier: Apache-2.0 */
#ifndef DTP_TYPES_H
#define DTP_TYPES_H

#include "Sig_Proc.h"

typedef struct { float X[6]; } Struct_Phs; /* A B C U V W */
typedef struct {
    float Cur_Peak_Max; /* 电流上限 A */
    Struct_Range Duty; /* 无量纲 */
} Struct_Bridge;

#endif
