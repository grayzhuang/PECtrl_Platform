/* SPDX-License-Identifier: Apache-2.0 */
#ifndef MTR_PARAM_H
#define MTR_PARAM_H

#include "DTP_Ctrl.h"

typedef enum { MTR_NONE = 0, MTR_DTPPMSM_01 = 1, MTR_DTPPMSM_02 = 2 } Enum_Mtr_ID;
typedef enum { MTR_MODAL = 1, MTR_SELF_MUTUAL = 2 } Enum_Mtr_Basis;

typedef struct {
    Enum_Mtr_ID e_ID;
    const char *Name;
    uint16_t Ver, Np;
    float Rs, Psif, Wdg_Shift, J; /* 每相 Ω、每组 Wb、电角 rad、kg·m² */
    Enum_Mtr_Basis e_Basis;
    Struct_Axes Modal; /* H */
    float Self_Dx, Self_Qx, Mutual_Dx, Mutual_Qx; /* H，与 Modal 互斥 */
} Struct_Mtr_Param;

const Struct_Mtr_Param *Mtr_Param_Find(Enum_Mtr_ID e_Mtr_ID);
bool Mtr_Param_Convert(const Struct_Mtr_Param *Record, Struct_Mtr *Mtr);

#endif
