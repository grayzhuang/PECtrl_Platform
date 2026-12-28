/* SPDX-License-Identifier: Apache-2.0 */
#include "Mtr_Param.h"
#include <stddef.h>
#include <math.h>

/* 两组对称、星点悬浮的合成电机，仅作软件回归。 */
static const Struct_Mtr_Param Mtr_Lib[] = {
    {MTR_DTPPMSM_01, "DTPPMSM_01", 1, 4, 0.1f, 0.05f, PE_PI_DIV_6_F, 0.01f,
     MTR_MODAL, {{0.002f, 0.002f, 0.001f, 0.001f}}, 0, 0, 0, 0},
    {MTR_DTPPMSM_02, "DTPPMSM_02", 1, 5, 0.2f, 0.04f, PE_PI_DIV_6_F, 0.015f,
     MTR_SELF_MUTUAL, {{0}}, 0.002f, 0.003f, 0.0005f, 0.001f}
};

const Struct_Mtr_Param *Mtr_Param_Find(Enum_Mtr_ID e_Mtr_ID)
{
    const Struct_Mtr_Param *Found = NULL;
    for (size_t i = 0; i < sizeof Mtr_Lib / sizeof Mtr_Lib[0]; ++i) {
        if (Mtr_Lib[i].e_ID != e_Mtr_ID) continue;
        if (Found) return NULL;
        Found = &Mtr_Lib[i];
    }
    return Found;
}

bool Mtr_Param_Convert(const Struct_Mtr_Param *Record, Struct_Mtr *Mtr)
{
    if (!Record || !Mtr || !Record->Ver || !Record->Name || !Record->e_ID ||
        Record->Wdg_Shift != PE_PI_DIV_6_F || !isfinite(Record->J) || Record->J <= 0) return false;
    Struct_Mtr Cand = {Record->Rs, Record->Psif, Record->Modal, Record->Np};
    if (Record->e_Basis == MTR_SELF_MUTUAL) {
        for (int i = 0; i < PE_AXES; ++i) if (Record->Modal.X[i] != 0) return false;
        Cand.Inductance = (Struct_Axes){{Record->Self_Dx + Record->Mutual_Dx, Record->Self_Qx + Record->Mutual_Qx,
                                 Record->Self_Dx - Record->Mutual_Dx, Record->Self_Qx - Record->Mutual_Qx}};
    } else if (Record->e_Basis != MTR_MODAL || Record->Self_Dx || Record->Self_Qx || Record->Mutual_Dx || Record->Mutual_Qx)
        return false;
    if (!Mtr_Valid(&Cand)) return false;
    *Mtr = Cand;
    return true;
}
