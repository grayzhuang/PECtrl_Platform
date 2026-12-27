/* SPDX-License-Identifier: Apache-2.0 */
#ifndef DTP_CTRL_INTERNAL_H
#define DTP_CTRL_INTERNAL_H

#include "Cur_Cmd_Gen.h"

typedef struct { float c, s; } PeRotation;
#if PE_UNIT_TEST
void UT_phase_trig(const float angle[2], bool shared, PeRotation pair[2]);
#endif
/* 只借用本次调用的非空对象，候选和输入分离。采样角与作用角已扣相移并归一化。 */
/* 同刻且绑定 30° 时可传 shared=true，此时仅读基准角 [0]，否则两角均须有效。 */
bool Cur_Fbk_Calc(const PePhases *phase, const float sample[2], bool shared, PeAxes *axes);
bool Cur_Phase_Calc(const PeAxes *axes, const float center[2], bool shared, PePhases *phase);
bool Axes_Dual_Calc(const PeAxes *axes, PeDq pair[2]);

/* 独立输入在边界分担校验。电压和桥配置按相同桥号取用。 */
bool PWM_Bridge_Check(const PeBridge *b, float Vdc);
bool Cur_Gains_Check(const PeCurrentGains *g, const PeAxes *old);
/* 借用已校验的机器和搜索表，全部候选通过才写出首点转矩系数。 */
bool PeSearch_Bind(const PeMachine *m, const PeSearch *s, float *first);

/* 活动组或独立边界已确认机器、静态域、运动量和各自的实时输入。
 * limits 是含零的交集，转矩已限幅。角度可回绕，谐波仍按原输入角计算。
 * 独立给定的 base 传空。调制窗口由整拍绑定或独立入口形成。 */
bool pe_command_prepared(const PeMachine *m, const PeSearch *s, PeRange limits,
                         const PeBridge bridge[2], const PeBaseLimits *base, const float Dc_Bus_Volt_Meas[2],
                         float w, float angle, float torque, const PeDq *direct, PePoint *out);
/* 独立入口在本级成功后才改写调用者结果。 */
bool pe_current_staged(const PeMachine *m, const PeCurrentGains *g, const PeAxes *ref,
                       const PeAxes *feedback, float omega, const PeAxes *old, PeRegulation *out);
bool pe_modulate_staged(const PePhases *voltage, const PeBridge bridge[2],
                        const float Dc_Bus_Volt_Meas[2], float Vdc_Mod_Min, PeModulation *out);
/* 以下两个函数只写独占候选区。失败时调用者丢弃整组，不发布中间结果。 */
bool pe_current_prepared(const PeMachine *m, const PeCurrentGains *g, const PeAxes *ref,
                         const PeAxes *feedback, float omega, const PeAxes *old, PeRegulation *out);
bool pe_modulate_prepared(const PePhases *voltage, const PeBridge bridge[2],
                          const PeDutyWindow window[2], const float Dc_Bus_Volt_Meas[2],
                          float Vdc_Mod_Min, PeModulation *out);
#endif
