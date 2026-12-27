/* SPDX-License-Identifier: Apache-2.0 */
#ifndef FLT_DIAG_INTERNAL_H
#define FLT_DIAG_INTERNAL_H

#include "Flt_Diag.h"

/* 独占的状态和只读证据均已提供，二者不重叠。返回本次证据是否有效。 */
bool Flt_Prot_Step(Struct_Flt_Confirm *State, const Struct_Flt_Evidence *In, uint32_t On, uint32_t Off);

#endif
