/* SPDX-License-Identifier: Apache-2.0 */
#include "Sim_PWM_ISR.h"
#include "PC_PWM_ISR.h"
#include <string.h>

typedef char StateFits[(sizeof(PeTarget) <= PE_ISR_STATE) ? 1 : -1];
typedef char DiagFits[(PE_ISR_DIAG == PE_DIAG_COUNT && PE_ISR_EVENT == PE_EVT_COUNT) ? 1 : -1];

/* C Caller 只交换主机快照。一次离散事件只反馈一份状态，重复求值不修改拍初值。 */
void pe_sim_pwm_isr(const double samples[11], double motor, const double options[14],
                    const uint8_t previous[PE_ISR_STATE], double control[19],
                    float Diag[PE_ISR_DIAG], uint32_t event[PE_ISR_EVENT],
                    uint8_t next[PE_ISR_STATE], uint16_t *ok)
{
    PeTarget t;
    memcpy(&t, previous, sizeof t);
    const PeIsrOptions opt = {options[0]!=0, options[1]!=0, options[2],
        options[3]!=0, {options[4],options[5]}, options[6],options[7],options[8],options[9]};
    const MtrId_t id = motor == 1 ? MTR_DTPPMSM_01 : motor == 2 ? MTR_DTPPMSM_02 : MTR_NONE;
    if (!t.rte.initialized) {
        PeDriveConfig c = ProductConfig_Default();
        c.motor = id;
        *ok = pe_target_init(&t, &c) == PE_OK;
        if (*ok && opt.raw_io && !pe_isr_adc_start(&t, options+10)) {
            *ok = 0;
            t.rte.initialized = false;
        }
    } else {
        *ok = t.rte.active.config.motor == id;
    }
    if (*ok) *ok = pe_isr_host_step(&t, &opt, samples, control, Diag, event);
    if (!*ok) {
        memset(control, 0, sizeof(double)*PE_REPLAY_OUTPUTS);
        memset(Diag, 0, sizeof(float)*PE_ISR_DIAG);
        memset(event, 0, sizeof(uint32_t)*PE_ISR_EVENT);
    }
    memcpy(next, &t, sizeof t);
    memset(next + sizeof t, 0, PE_ISR_STATE - sizeof t);
}
