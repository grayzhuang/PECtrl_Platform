/* SPDX-License-Identifier: Apache-2.0 */
#ifndef PE_SERVICES_INTERNAL_H
#define PE_SERVICES_INTERNAL_H

#include "pe_services.h"

/* 仅供已核对活动版资格的 RTE 使用。静态桥区间已校验，六路请求仍须逐相复核。 */
bool pe_pwm_compare_prepared(const PeActuation *request, const PeBridge bridge[2],
                             uint16_t top, uint16_t compare[6]);

#endif
