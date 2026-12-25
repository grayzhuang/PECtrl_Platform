/* SPDX-License-Identifier: Apache-2.0 */
#ifndef PE_SERVICES_H
#define PE_SERVICES_H

#include "pe_drive_io.h"

typedef struct {
    uint16_t max_code;
    float zero, scale; /* 原始码、每码工程量，允许负极性 */
} PeAdc;
typedef struct {
    uint16_t top, compare[6], written;
    bool inhibited, accepted;
} PePwm;

/* 异常不写出工程量。PWM 逻辑高有效，最近整数取整，需同时满足两桥区间。 */
bool pe_adc_convert(uint16_t code, PeAdc calibration, float *value);
/* 仅适配已解码的双位电平。目标、整机限矩及来源须由上游显式映射。
 * 冲突时撤销有效位，调用者仍须把失效命令送往沿判定。 */
bool pe_command_pair(uint16_t enable, uint16_t reset, bool mapped, PeDriveCommand *command);
bool pe_pwm_compare(const PeActuation *request, const PeBridge bridge[2],
                    uint16_t top, uint16_t compare[6]);

#endif
