/* SPDX-License-Identifier: Apache-2.0 */
#ifndef DRIVE_REPLAY_H
#define DRIVE_REPLAY_H
#include "Drive_PC.h"

/* 输入为六相 A、机械角 rad、总转矩 N·m（ISR 速度模式为 r/min）、使能、有效掩码、
 * 停机改阻值 Ω（零为无请求）、ABC 和 UVW 母线实测 V、母线有效掩码（0～3）。
 * 输出为六路逻辑占空比、普通 PWM 许可、四轴反馈 A、四轴积分 V、故障、版本、模式、活动电阻 Ω。 */
enum { PE_REPLAY_INPUTS = 14, PE_REPLAY_OUTPUTS = 19 };
bool pe_replay_fields_valid(const double *u);
static inline bool pe_replay_status_ok(PeStatus status)
{
    return status == PE_OK || status == PE_WAIT || status == PE_REJECTED;
}
bool pe_replay_input(PeDriveRte *r, uint32_t k, const double *input, PeDriveInput *frame);
void pe_replay_output(const PeDriveRte *r, const PeDriveOutput *result, double *output);
/* 两种主机输出共用，调用方已按模式给出前六列，本函数只写第 7 至 19 列。 */
void Sim_Out_Write(const PeDriveRte *r, const PeDriveOutput *out, double *y);
bool pe_replay_step(PeDriveRte *r, uint32_t k, const double *input, double *output);
#endif
