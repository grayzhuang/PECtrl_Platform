/* SPDX-License-Identifier: Apache-2.0 */
#ifndef CUR_CMD_GEN_H
#define CUR_CMD_GEN_H

#include "DTP_Ctrl.h"

#define PE_MAX_POINTS 8
#define PE_MAX_HARMONICS 4
typedef struct { int16_t order; float amplitude, phase; } PeHarmonic;
typedef struct {
    PeRange torque; /* 整机 N·m，必须含零 */
    float min_d, min_factor; /* 最小直轴 A，最小正转矩系数 N·m/A */
    float points[PE_MAX_POINTS]; /* 首点必须为零，其后为已核验的候选 */
    uint16_t count, weakening_start; /* 从该下标开始为弱磁扩展，等于 count 表示关闭 */
    bool derate;
    PeHarmonic harmonics[PE_MAX_HARMONICS]; /* 同步系阶次、峰值 A、相位 rad */
    uint16_t harmonic_count;
    float harmonic_speed; /* 已验证的最大电角速度绝对值 rad/s */
} PeSearch;

/* 整拍随参数版发布的静态约束。母线电压仍逐拍读取。 */
typedef struct { float width, mid; } PeDutyWindow;
typedef struct {
    float first_factor, peak; /* 首点转矩系数 N·m/A，两桥较小峰值 A */
    PeDutyWindow duty[2];
} PeBaseLimits;
typedef struct {
    PeAxes current;
    float estimate, factor;
    bool derated, weakening, injection_removed;
} PePoint;

bool pe_search_valid(const PeSearch *search);
float pe_torque_estimate(const PeMachine *machine, PeAxes current);
/* direct 非空时仅接受授权的共模 d、q (A)，否则按总转矩求解。
 * 各组输入和输出不重叠。两路实测电压 V，速度 rad/s，电角 rad。失败时不得使用旧结果。 */
bool pe_current_command(const PeMachine *machine, const PeSearch *search,
                        const PeBridge bridge[2], const float Dc_Bus_Volt_Meas[2],
                        float omega, float angle, float torque, const PeDq *direct, PePoint *out);
/* 本拍转矩交集 limits（N·m）须含零且不超出 search->torque。
 * 搜索表在调用期间只读，不保存引用。其余约定同 pe_current_command。 */
bool pe_current_command_in_range(const PeMachine *machine, const PeSearch *search,
                                 PeRange limits, const PeBridge bridge[2],
                                 const float Dc_Bus_Volt_Meas[2], float omega, float angle,
                                 float torque, const PeDq *direct, PePoint *out);

#endif
