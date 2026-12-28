/* SPDX-License-Identifier: Apache-2.0 */
#ifndef TEST_DRIVE_INTERNAL_H
#define TEST_DRIVE_INTERNAL_H

#include "Drive_PC.h"
#include "Test_Common.h"

/* 仅供整机测试库共享，每个用例自备实例和初态。 */
extern const float Test_Bus[2];
Struct_Drive_In Test_Frame(const Struct_Drive_RTE *RTE, uint32_t k);
Enum_Status Test_Step(Struct_Drive_RTE *RTE, Struct_Drive_In In, Struct_Drive_Out *Out);
int Test_Startup(Struct_Drive_RTE *RTE, Struct_Drive_Out *Out, uint32_t Inst);

int Test_Motion_Feedback(void);
int Test_Spd(void);
int Test_Trace(void);
int Test_Timing(void);
int Test_Admission(void);
int Test_Reg_Rst(void);
int Test_Drive_Cmd(void);
int Test_Bootstrap(void);
int Test_Bus_Protection(void);
int Test_PWM_Permission(void);
int Test_Elec(void);
int Test_Dynamic_Lim(void);
int Test_Param_Calib(void);
int Test_Publication(void);
int Test_Rate_Update(void);
int Test_Snapshot(void);
int Test_Qualification(void);
int Test_Isolation(void);

#endif
