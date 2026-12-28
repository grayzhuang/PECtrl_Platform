/* SPDX-License-Identifier: Apache-2.0 */
#ifndef TEST_F28335_DRV_INTERNAL_H
#define TEST_F28335_DRV_INTERNAL_H

#include "DSP28x_Project.h"
#include "F28335_Target.h"
#include "Drive_PC.h"
#include "Test_Common.h"

/* 获取采样和模拟零点装载时使用同一组寄存器替身。 */
extern const float Test_Bus[2];
extern struct EPWM_REGS *const Phs[6];
void Test_PWM_Zero_Load(void);
Struct_F28335_Raw Test_Sample(void);

int Test_ADC_Sources(void);
int Test_ADC_Switch(void);
int Test_ADC_Evidence(void);
int Test_ADC_Concurrent(void);
int Test_ADC_Zero(void);
int Test_ADC_Zero_Fail(void);
int Test_PWM(void);
int Test_Trips(void);

#endif
