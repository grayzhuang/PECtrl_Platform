/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file Sim_PWM_ISR.c
 * @brief Simulink C Caller 的 PWM 中断适配与跨拍状态传递。
 */

#include "Sim_PWM_ISR.h"
#include "PC_PWM_ISR.h"
#include <string.h>

typedef char State_Fits[(sizeof(Struct_F28335_Target) <= PE_ISR_STATE) ? 1 : -1];
typedef char Diag_Fits[(PE_ISR_DIAG == PE_DIAG_COUNT && PE_ISR_EVENT == PE_EVT_COUNT) ? 1 : -1];

/** @brief 从 Pre 恢复局部实例，首次建立原码路径时读取 ADC 设置，成功或失败均写回 Next 并清零尾部。 */
void Sim_PWM_ISR(const double Samples[14], double Mtr_ID, const double Opt[12],
                 const uint8_t Pre[PE_ISR_STATE], double Ctrl[19], float Diag[PE_ISR_DIAG],
                 uint32_t Evt[PE_ISR_EVENT], uint8_t Next[PE_ISR_STATE], uint16_t *is_OK)
{
    Struct_F28335_Target Target;
    memcpy(&Target, Pre, sizeof Target);
    const Struct_ISR_Opt ISR_Opt = {Opt[0]!=0, Opt[1]!=0, Opt[2],
        Opt[3]!=0, Opt[4],Opt[5],Opt[6],Opt[7]};
    const Enum_Mtr_ID e_Mtr_ID = Mtr_ID == 1 ? MTR_DTPPMSM_01 : Mtr_ID == 2 ? MTR_DTPPMSM_02 : MTR_NONE;
    if (!Target.RTE.is_Init) {
        Struct_Drive_Cfg Cfg = Product_Cfg_Default();
        Cfg.e_Mtr = e_Mtr_ID;
        *is_OK = F28335_Target_Init(&Target, &Cfg) == PE_OK;
        if (*is_OK && ISR_Opt.is_Raw_IO && !PC_ADC_Init(&Target, Opt+8)) {
            *is_OK = 0;
            Target.RTE.is_Init = false;
        }
    } else {
        *is_OK = Param_Active_Get(&Target.RTE)->Cfg.e_Mtr == e_Mtr_ID;
    }
    if (*is_OK) *is_OK = PC_PWM_ISR(&Target, &ISR_Opt, Samples, Ctrl, Diag, Evt);
    if (!*is_OK) {
        memset(Ctrl, 0, sizeof(double)*PE_REPLAY_OUTPUTS);
        memset(Diag, 0, sizeof(float)*PE_ISR_DIAG);
        memset(Evt, 0, sizeof(uint32_t)*PE_ISR_EVENT);
    }
    memcpy(Next, &Target, sizeof Target);
    memset(Next + sizeof Target, 0, PE_ISR_STATE - sizeof Target);
}
