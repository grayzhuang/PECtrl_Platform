/* SPDX-License-Identifier: Apache-2.0 */
#ifndef BSW_SERVICE_INTERNAL_H
#define BSW_SERVICE_INTERNAL_H

#include "BSW_Service.h"

/* 初始化或独立量化时调用。指针有效，top 非零，静态区间已校验，任一桥无解时不发布。 */
bool pe_pwm_bounds_prepare(const PeBridge bridge[2], uint16_t top, PePwmBounds *out);

/* 同拍自产 Duty 已限幅，量化只处理舍入后的整数范围。 */
void pe_pwm_compare_prepared(const PePhases *duty, PePwm *pwm);

#endif
