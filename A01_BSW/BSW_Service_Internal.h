/* SPDX-License-Identifier: Apache-2.0 */
#ifndef BSW_SERVICE_INTERNAL_H
#define BSW_SERVICE_INTERNAL_H

#include "BSW_Service.h"

/* 初始化或独立量化时调用。指针有效，静态区间已校验，任一桥无解时不发布。 */
bool pe_pwm_bounds_prepare(const PeBridge bridge[2], uint16_t top, PePwmBounds *out);

/* submit 已准入 PWM。输入不重叠，初始化已绑定正周期和两桥边界。成功只写 compare。 */
bool pe_pwm_compare_prepared(const PePhases *duty, const PeBridge bridge[2],
                             PePwm *pwm);

#endif
