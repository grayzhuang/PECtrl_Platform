/* SPDX-License-Identifier: Apache-2.0 */
#include "Mtr_Param.h"
#include <stddef.h>
#include <math.h>

/* 两组对称、星点悬浮的合成电机，仅作软件回归。 */
static const MtrParam_t Par_MtrLib[] = {
    {MTR_DTPPMSM_01, "DTPPMSM_01", 1, 4, 0.1f, 0.05f, PE_PI_DIV_6_F, 0.01f,
     MTR_MODAL, {{0.002f, 0.002f, 0.001f, 0.001f}}, 0, 0, 0, 0},
    {MTR_DTPPMSM_02, "DTPPMSM_02", 1, 5, 0.2f, 0.04f, PE_PI_DIV_6_F, 0.015f,
     MTR_SELF_MUTUAL, {{0}}, 0.002f, 0.003f, 0.0005f, 0.001f}
};

const MtrParam_t *MtrParam_Find(MtrId_t id)
{
    const MtrParam_t *found = NULL;
    for (size_t i = 0; i < sizeof Par_MtrLib / sizeof Par_MtrLib[0]; ++i) {
        if (Par_MtrLib[i].id != id) continue;
        if (found) return NULL;
        found = &Par_MtrLib[i];
    }
    return found;
}

bool MtrParam_Convert(const MtrParam_t *r, PeMachine *machine)
{
    if (!r || !machine || !r->version || !r->name || !r->id ||
        r->shift != PE_PI_DIV_6_F || !isfinite(r->inertia) || r->inertia <= 0) return false;
    PeMachine m = {r->resistance, r->flux, r->modal, r->pairs};
    if (r->basis == MTR_SELF_MUTUAL) {
        for (int i = 0; i < PE_AXES; ++i) if (r->modal.x[i] != 0) return false;
        m.inductance = (PeAxes){{r->self_d + r->mutual_d, r->self_q + r->mutual_q,
                                 r->self_d - r->mutual_d, r->self_q - r->mutual_q}};
    } else if (r->basis != MTR_MODAL || r->self_d || r->self_q || r->mutual_d || r->mutual_q)
        return false;
    if (!pe_machine_valid(&m)) return false;
    *machine = m;
    return true;
}
