/* SPDX-License-Identifier: Apache-2.0 */
#ifndef SIM_PWM_ISR_H
#define SIM_PWM_ISR_H
#include <stdint.h>

/* 单个虚拟 MCU 的完整状态，仅在同一主机进程中回送。 */
#define PE_ISR_STATE 4096
#define PE_ISR_DIAG 76
#define PE_ISR_EVENT 79

void pe_sim_pwm_isr(const double samples[11], double motor, const double options[14],
                    const uint8_t previous[PE_ISR_STATE], double control[19],
                    float Diag[PE_ISR_DIAG], uint32_t event[PE_ISR_EVENT],
                    uint8_t next[PE_ISR_STATE], uint16_t *ok);
#endif
