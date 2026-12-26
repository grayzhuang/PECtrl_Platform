/* SPDX-License-Identifier: Apache-2.0 */
#ifndef MTR_PARAM_H
#define MTR_PARAM_H

#include "DTP_Ctrl.h"

typedef enum { MTR_NONE = 0, MTR_DTPPMSM_01 = 1, MTR_DTPPMSM_02 = 2 } MtrId_t;
typedef enum { MTR_MODAL = 1, MTR_SELF_MUTUAL = 2 } MtrBasis_t;

typedef struct {
    MtrId_t id;
    const char *name;
    uint16_t version, pairs;
    float resistance, flux, shift, inertia; /* 每相 Ω、每组 Wb、电角 rad、kg·m² */
    MtrBasis_t basis;
    PeAxes modal; /* H */
    float self_d, self_q, mutual_d, mutual_q; /* H，与 modal 互斥 */
} MtrParam_t;

const MtrParam_t *MtrParam_Find(MtrId_t id);
bool MtrParam_Convert(const MtrParam_t *record, PeMachine *machine);

#endif
