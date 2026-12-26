/* SPDX-License-Identifier: Apache-2.0 */
#ifndef PE_FAULT_INTERNAL_H
#define PE_FAULT_INTERNAL_H

#include "pe_fault.h"

/* 独占的状态和只读证据均已提供，二者不重叠。返回本次证据是否有效。 */
bool Flt_Prot_Step(PeConfirm *state, const PeEvidence *input, uint32_t on, uint32_t off);

#endif
