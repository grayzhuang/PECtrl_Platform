/* SPDX-License-Identifier: Apache-2.0 */
#ifndef DTP_CTRL_INTERNAL_H
#define DTP_CTRL_INTERNAL_H

#include "Cur_Cmd_Gen.h"

typedef struct { float Cos, Sin; } Struct_Rotation;
#if PE_UNIT_TEST
void UT_Phs_Trig(const float Ang[2], bool is_Shared, Struct_Rotation Pair[2]);
#endif
/* 只借用本次调用的非空对象，候选和输入分离。采样角与作用角已扣相移并归一化。 */
/* 同刻且绑定 30° 时可传 is_Shared=true，此时仅读基准角 [0]，否则两角均须有效。 */
bool Cur_Fbk_Step(const Struct_Phs *Phs, const float Sample[2], bool is_Shared, Struct_Axes *Axes);
bool Cur_Phs_Step(const Struct_Axes *Axes, const float Center[2], bool is_Shared, Struct_Phs *Phs);
bool Dual_Dq_iTransCmdm(const Struct_Axes *Axes, Struct_Dq Pair[2]);

/* 独立输入在边界分担校验。电压和桥配置按相同桥号取用。 */
bool PWM_Bridge_Valid(const Struct_Bridge *Bridge, float Vdc);
bool Cur_Gain_Valid(const Struct_Cur_Gain *Gain, const Struct_Axes *Old);
/* 借用已校验的机器和搜索表，全部候选通过才写出首点转矩系数。 */
bool Search_Bind(const Struct_Mtr *Mtr, const Struct_Cur_Search *Search, float *First);

/* 活动组或独立边界已确认机器、静态域、运动量和各自的实时输入。
 * Trq_Lim 是含零的交集，转矩已限幅。角度可回绕，谐波仍按原输入角计算。
 * 独立给定的 Base 传空。调制窗口由整拍绑定或独立入口形成。 */
bool Cur_Cmd_Gen_Prepared_Step(const Struct_Mtr *Mtr, const Struct_Cur_Search *Search,
                               Struct_Range Trq_Lim, const Struct_Bridge Bridge[2],
                               const Struct_Base_Lim *Base, const float Dc_Bus_Volt_Meas[2], float Omega,
                               float Ang, float Trq, const Struct_Dq *Direct, Struct_Cur_Point *Out);
/* 独立入口在本级成功后才改写调用者结果。 */
bool Cur_Ctrl_Staged_Step(const Struct_Mtr *Mtr, const Struct_Cur_Gain *Gain, const Struct_Axes *Ref,
                          const Struct_Axes *Fbk, float Omega, const Struct_Axes *Old,
                          Struct_Cur_Reg *Out);
bool PWM_Mod_Staged_Step(const Struct_Phs *Volt, const Struct_Bridge Bridge[2],
                         const float Dc_Bus_Volt_Meas[2], float Vdc_Mod_Min, Struct_Mod *Out);
/* 以下两个函数只写独占候选区。失败时调用者丢弃整组，不发布中间结果。 */
bool Cur_Ctrl_Prepared_Step(const Struct_Mtr *Mtr, const Struct_Cur_Gain *Gain, const Struct_Axes *Ref,
                            const Struct_Axes *Fbk, float Omega, const Struct_Axes *Old,
                            Struct_Cur_Reg *Out);
bool PWM_Mod_Prepared_Step(const Struct_Phs *Volt, const Struct_Bridge Bridge[2],
                           const Struct_Duty_Window Window[2], const float Dc_Bus_Volt_Meas[2],
                           float Vdc_Mod_Min, Struct_Mod *Out);
#endif
