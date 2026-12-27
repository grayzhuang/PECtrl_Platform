/* SPDX-License-Identifier: Apache-2.0 */
#ifndef CUR_CMD_GEN_H
#define CUR_CMD_GEN_H

#include "DTP_Ctrl.h"

#define PE_MAX_POINTS 8
#define PE_MAX_HARMONICS 4
typedef struct { int16_t Order; float Amplitude, Phs; } Struct_Harm;
typedef struct {
    Struct_Range Trq; /* 整机 N·m，必须含零 */
    float Min_Dx, Min_Factor; /* 最小直轴 A，最小正转矩系数 N·m/A */
    float Points[PE_MAX_POINTS]; /* 首点必须为零，其后为已核验的候选 */
    uint16_t Cnt, Weakening_Start; /* 从该下标开始为弱磁扩展，等于 Cnt 表示关闭 */
    bool is_Derate;
    Struct_Harm Harm[PE_MAX_HARMONICS]; /* 同步系阶次、峰值 A、相位 rad */
    uint16_t Harm_Cnt;
    float Harm_Spd; /* 已验证的最大电角速度绝对值 rad/s */
} Struct_Cur_Search;

/* 整拍随参数版发布的静态约束。母线电压仍逐拍读取。 */
typedef struct { float Width, Mid; } Struct_Duty_Window;
typedef struct {
    float First_Factor, Peak; /* 首点转矩系数 N·m/A，两桥较小峰值 A */
    Struct_Duty_Window Duty[2];
} Struct_Base_Lim;
typedef struct {
    Struct_Axes Cur;
    float Est, Factor;
    bool is_Derated, is_Weakening, is_Injection_Removed;
} Struct_Cur_Point;

bool Search_Valid(const Struct_Cur_Search *Search);
float Trq_Est_Step(const Struct_Mtr *Mtr, Struct_Axes Cur);
/* Direct 非空时仅接受授权的共模 d、q (A)，否则按总转矩求解。
 * 各组输入和输出不重叠。两路实测电压 V，速度 rad/s，电角 rad。失败时不得使用旧结果。 */
bool Cur_Cmd_Gen_Step(const Struct_Mtr *Mtr, const Struct_Cur_Search *Search,
                      const Struct_Bridge Bridge[2], const float Dc_Bus_Volt_Meas[2], float Omega,
                      float Ang, float Trq, const Struct_Dq *Direct, Struct_Cur_Point *Out);
/* 本拍转矩交集 Trq_Lim（N·m）须含零且不超出 Search->Trq。
 * 搜索表在调用期间只读，不保存引用。其余约定同 Cur_Cmd_Gen_Step。 */
bool Cur_Cmd_Gen_Range_Step(const Struct_Mtr *Mtr, const Struct_Cur_Search *Search, Struct_Range Trq_Lim,
                            const Struct_Bridge Bridge[2], const float Dc_Bus_Volt_Meas[2], float Omega,
                            float Ang, float Trq, const Struct_Dq *Direct, Struct_Cur_Point *Out);

#endif
