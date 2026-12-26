/* SPDX-License-Identifier: Apache-2.0 */
#ifndef PE_REPLAY_H
#define PE_REPLAY_H
#include "pe_drive_pc.h"

/* 输入为六相 A、机械角 rad、总转矩 N·m（ISR 速度模式为 r/min）、使能、有效掩码、
 * 停机改阻值 Ω（零为无请求）。
 * 输出为六路逻辑占空比、普通 PWM 许可、四轴反馈 A、四轴积分 V、故障、版本、模式、活动电阻 Ω。 */
enum { PE_REPLAY_INPUTS = 11, PE_REPLAY_OUTPUTS = 19 };
bool pe_replay_input(PeDriveRte *r, uint32_t k, const double *input, PeDriveInput *frame);
void pe_replay_output(const PeDriveRte *r, const PeDriveOutput *result, double *output);
bool pe_replay_step(PeDriveRte *r, uint32_t k, const double *input, double *output);
#endif
