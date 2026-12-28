/* SPDX-License-Identifier: Apache-2.0 */
#ifndef F28335_DRV_INTERNAL_H
#define F28335_DRV_INTERNAL_H

#include "F28335_Drv.h"

/* eCAN 邮箱收发与 PWM 采集共用，Bus-Off 时取消七个发送邮箱的待发请求。 */
#define CAN_TX_MASK 0xdf000000UL
#define CAN_BO (1UL << 18)

#endif
