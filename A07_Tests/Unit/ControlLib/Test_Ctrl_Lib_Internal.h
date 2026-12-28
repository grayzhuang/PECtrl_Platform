/* SPDX-License-Identifier: Apache-2.0 */
#ifndef TEST_CTRL_LIB_INTERNAL_H
#define TEST_CTRL_LIB_INTERNAL_H

#include "DTP_Ctrl_Internal.h"
#include "Test_Common.h"

extern const Struct_Bridge Standard;
extern const Struct_Mtr Nominal_Mtr;

int Test_Phs_Coefficients(void);
int Test_Transform(void);
int Test_Mod(void);
int Test_Mod_Div(void);
int Test_Cur(void);
int Test_Allocation(void);

#endif
