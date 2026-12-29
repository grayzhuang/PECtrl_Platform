/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file F28335_Drv_Internal.h
 * @brief 采集和通信驱动共用的 eCAN 发送邮箱与总线状态掩码。
 */

#ifndef F28335_DRV_INTERNAL_H
#define F28335_DRV_INTERNAL_H

#include "F28335_Drv.h"

/* eCAN 邮箱收发与 PWM 采集共用，Bus-Off 时取消七个发送邮箱的待发请求。 */
#define CAN_TX_MASK 0xdf000000UL /* 发送邮箱 31、30、28～24，排除 29 和接收邮箱 1。 */
#define CAN_BO (1UL << 18) /* CANES 中的总线离线状态位。 */

#endif
