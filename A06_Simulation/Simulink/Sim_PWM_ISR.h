/* SPDX-License-Identifier: Apache-2.0 */
#ifndef SIM_PWM_ISR_H
#define SIM_PWM_ISR_H
#include <stdint.h>

/* 单个虚拟 MCU 的完整状态，仅在同一主机进程中回送。 */
#define PE_ISR_STATE 4096
#define PE_ISR_DIAG 77
#define PE_ISR_EVENT 80

void Sim_PWM_ISR(const double Samples[14], double Mtr_ID, const double Opt[12],
                 const uint8_t Pre[PE_ISR_STATE], double Ctrl[19], float Diag[PE_ISR_DIAG],
                 uint32_t Evt[PE_ISR_EVENT], uint8_t Next[PE_ISR_STATE], uint16_t *is_OK);
#endif
