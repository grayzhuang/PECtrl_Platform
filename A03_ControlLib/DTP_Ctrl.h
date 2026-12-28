/* SPDX-License-Identifier: Apache-2.0 */
#ifndef DTP_CTRL_H
#define DTP_CTRL_H

#include "PWM_Mod.h"
#include <stdint.h>

/* 两组相轴均已对齐。轴序固定，电流取相峰值 A，电压取 V。 */
enum { PE_MD, PE_MQ, PE_DD, PE_DQ, PE_AXES };
typedef struct { float X[PE_AXES]; } Struct_Axes;
typedef struct { float Dx, Qx; } Struct_Dq;
typedef struct {
    float Rs, Psif; /* 每相 Ω，每组 Wb */
    Struct_Axes Inductance;      /* 模态 H */
    uint16_t Np;
} Struct_Mtr;
typedef struct {
    Struct_Axes Kp, Ki_Ts;
    Struct_Range Volt[PE_AXES];
    bool is_Decouple;
} Struct_Cur_Gain;
typedef struct {
    /* PI 限幅前电压、限幅后叠加前馈得到的指令和积分候选均以 V 计。 */
    Struct_Axes Volt_Cmd, Integral_Cand, Volt_PI_Pre_Sat, Volt_Ff;
    uint16_t PI_Lim_Mask;
} Struct_Cur_Reg;

/* 所有指针必须有效，输入与输出分离。false 时丢弃整组。
 * 角度为已经扣除对应绕组偏移的电角 rad，速度为电角速度 rad/s。 */
bool Mtr_Valid(const Struct_Mtr *Mtr);
bool Bridge_Valid(const Struct_Bridge *Bridge);
bool TransCmdm(const Struct_Dq Pair[2], Struct_Axes *Axes);
bool iTransCmdm(const Struct_Axes *Axes, Struct_Dq Pair[2]);
bool Phs_To_Axes(const Struct_Phs *Phs, const float Theta_Elec[2], Struct_Axes *Axes);
bool Axes_To_Phs(const Struct_Axes *Axes, const float Theta_Elec[2], Struct_Phs *Phs);
bool Cur_Decouple_Step(const Struct_Mtr *Mtr, Struct_Axes Fbk, float Omega_Elec, Struct_Axes *Out);
bool Cur_Ctrl_Step(const Struct_Mtr *Mtr, const Struct_Cur_Gain *Gain, Struct_Axes Ref, Struct_Axes Fbk,
                   float Omega_Elec, Struct_Axes Integral_Old, Struct_Cur_Reg *Out);
/* 引用版与值传递版共用同一求解过程。四轴输入在本次调用内只读，
 * 允许相互重用，均不得与 Out 重叠。全部通过后写入整组候选。 */
bool Cur_Ctrl_By_Ref_Step(const Struct_Mtr *Mtr, const Struct_Cur_Gain *Gain, const Struct_Axes *Ref,
                          const Struct_Axes *Fbk, float Omega_Elec, const Struct_Axes *Integral_Old,
                          Struct_Cur_Reg *Out);

#endif
