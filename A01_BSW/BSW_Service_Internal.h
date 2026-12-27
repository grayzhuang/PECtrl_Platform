/* SPDX-License-Identifier: Apache-2.0 */
#ifndef BSW_SERVICE_INTERNAL_H
#define BSW_SERVICE_INTERNAL_H

#include "BSW_Service.h"

/* 初始化或独立量化时调用。指针有效，Top 非零，静态区间已校验，任一桥无解时不发布。 */
bool PWM_Cmp_Lim_Prepare(const Struct_Bridge Bridge[2], uint16_t Top, Struct_PWM_Lim *Out);

/* 同拍自产 Duty 已限幅，量化只处理舍入后的整数范围。 */
void PWM_Cmp_Prepared_Step(const Struct_Phs *Duty, Struct_PWM *PWM);

#endif
