/* SPDX-License-Identifier: Apache-2.0 */
#ifndef DTP_CTRL_H
#define DTP_CTRL_H

#include "Sig_Proc.h"
#include <stdint.h>

/* 两组相轴均已对齐。轴序固定，电流取相峰值 A，电压取 V。 */
enum { PE_MD, PE_MQ, PE_DD, PE_DQ, PE_AXES };
typedef struct { float x[PE_AXES]; } PeAxes;
typedef struct { float d, q; } PeDq;
typedef struct { float x[6]; } PePhases; /* A B C U V W */
typedef struct {
    float resistance, flux; /* 每相 Ω，每组 Wb */
    PeAxes inductance;      /* 模态 H */
    uint16_t pairs;
} PeMachine;
typedef struct {
    float peak, reserve; /* 电流上限 A，预留电压 V */
    PeRange duty; /* 无量纲 */
} PeBridge;
typedef struct {
    PePhases duty;
    float span[2], scale[2]; /* 分桥跨度 V、无量纲电压比例 */
    uint16_t limiting; /* 位 0、1 对应 ABC、UVW */
    bool corrected; /* 至少一相占空比触及区间外并被限幅 */
} PeModulation;
typedef struct {
    PeAxes kp, ki_ts;
    PeRange voltage[PE_AXES];
    bool decouple;
} PeCurrentGains;
typedef struct {
    PeAxes voltage, next, raw, feedforward;
    uint16_t limited;
} PeRegulation;

/* 所有指针必须有效，输入与输出分离。false 时丢弃整组。
 * 角度为已经扣除对应绕组偏移的电角 rad，速度为电角速度 rad/s。 */
bool pe_machine_valid(const PeMachine *machine);
bool pe_bridge_valid(const PeBridge *bridge);
bool pe_dual_to_cmdm(const PeDq pair[2], PeAxes *axes);
bool pe_cmdm_to_dual(const PeAxes *axes, PeDq pair[2]);
bool pe_phase_to_axes(const PePhases *phase, const float angle[2], PeAxes *axes);
bool pe_axes_to_phase(const PeAxes *axes, const float angle[2], PePhases *phase);
/* 两路实测和调制下限均为 V，按 ABC、UVW 排列。 */
bool pe_modulate(const PePhases *voltage, const PeBridge bridge[2],
                 const float Dc_Bus_Volt_Meas[2], float Vdc_Mod_Min, PeModulation *out);
bool pe_decouple(const PeMachine *machine, PeAxes feedback, float omega, PeAxes *out);
bool pe_current_step(const PeMachine *machine, const PeCurrentGains *gains,
                     PeAxes ref, PeAxes feedback, float omega, PeAxes old,
                     PeRegulation *out);
/* 引用版与值传递版共用同一求解过程。四轴输入在本次调用内只读，
 * 允许相互重用，均不得与 out 重叠。全部通过后写入整组候选。 */
bool pe_current_step_ref(const PeMachine *machine, const PeCurrentGains *gains,
                         const PeAxes *ref, const PeAxes *feedback, float omega,
                         const PeAxes *old, PeRegulation *out);

#endif
