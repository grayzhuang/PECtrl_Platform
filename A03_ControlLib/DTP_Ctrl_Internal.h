/* SPDX-License-Identifier: Apache-2.0 */
#ifndef DTP_CTRL_INTERNAL_H
#define DTP_CTRL_INTERNAL_H

#include "Cur_Cmd_Gen.h"

/* 只借用本次调用的非空对象，候选和输入分离。采样角与作用角已扣相移并归一化。 */
bool Cur_Fbk_Calc(const PePhases *phase, const float sample[2], PeAxes *axes);
bool Cur_Phase_Calc(const PeAxes *axes, const float center[2], PePhases *phase);
bool Axes_Dual_Calc(const PeAxes *axes, PeDq pair[2]);

/* 独立输入在边界分担校验。电压和桥配置按相同桥号取用，运行中不读取配置的 dc。 */
bool PWM_Bridge_Check(const PeBridge *b, float dc);
bool Cur_Gains_Check(const PeCurrentGains *g, const PeAxes *old);
bool Cur_Cmd_Check(const PeMachine *m, const PeSearch *s, PeRange limits,
                   const PeBridge bridge[2], const float dc[2], float w, float angle,
                   float torque, const PeDq *direct, PePoint *out);
bool PWM_Mod_Check(const PePhases *voltage, const PeBridge bridge[2],
                   const float dc[2], PeModulation *out);

/* 活动组或独立边界已确认机器、静态域、运动量和各自的实时输入。
 * limits 是含零的交集，转矩已限幅。角度可回绕，谐波仍按原输入角计算。 */
bool pe_command_prepared(const PeMachine *m, const PeSearch *s, PeRange limits,
                         const PeBridge bridge[2], const float dc[2], float w, float angle,
                         float torque, const PeDq *direct, PePoint *out);
bool pe_current_prepared(const PeMachine *m, const PeCurrentGains *g, const PeAxes *ref,
                         const PeAxes *feedback, float omega, const PeAxes *old, PeRegulation *out);
bool pe_modulate_prepared(const PePhases *voltage, const PeBridge bridge[2],
                          const float dc[2], PeModulation *out);
#endif
