/* SPDX-License-Identifier: Apache-2.0 */
#ifndef CUR_CMD_GEN_H
#define CUR_CMD_GEN_H

#include "DTP_Ctrl.h"

#define PE_MAX_HARMONICS 4
typedef struct { int16_t Order; float Amplitude, Theta_Offs; } Struct_Harm;
typedef struct {
    Struct_Range Trq_Lim; /* 整机 N·m，必须含零 */
    float Min_Dx, Trq_Factor_Min; /* 最小直轴 A，最小正转矩系数 N·m/A */
    Struct_Harm Harm[PE_MAX_HARMONICS]; /* 同步系阶次、峰值 A、相位 rad */
    uint16_t Harm_Cnt;
    float Harm_Omega_Elec_Max; /* 已验证的最大电角速度绝对值 rad/s */
} Struct_Cur_Cmd_Cfg;

/* 整拍随参数版发布的给定与调制约束。 */
typedef struct { float Width, Mid; } Struct_Duty_Window;
typedef struct {
    float Trq_Factor_Zero_Dx, Cur_Peak_Max; /* 零直轴转矩系数 N·m/A，两桥较小峰值 A */
    Struct_Duty_Window Duty[2];
} Struct_Base_Lim;
typedef struct {
    Struct_Axes Cur;
    float Trq_Est, Trq_Factor;
    bool is_Derated, is_Injection_Removed;
} Struct_Cur_Point;

bool Cur_Cmd_Cfg_Valid(const Struct_Cur_Cmd_Cfg *Cur_Cmd_Cfg);
float Trq_Est_Step(const Struct_Mtr *Mtr, Struct_Axes Cur);
/* Direct 非空时调用方已授权共模 d、q (A)，先限直轴，再按剩余峰值和限矩限交轴。
 * 否则先限总转矩（N·m），再换算并限流。有限请求越界时返回有效给定并置 is_Derated。
 * 各组输入和输出不重叠。电角速度 rad/s，电角 rad。失败时不得使用旧结果。 */
bool Cur_Cmd_Gen_Step(const Struct_Mtr *Mtr, const Struct_Cur_Cmd_Cfg *Cur_Cmd_Cfg,
                      const Struct_Bridge Bridge[2], float Omega_Elec, float Theta_Elec, float Trq,
                      const Struct_Dq *Direct, Struct_Cur_Point *Out);
/* 本拍转矩交集 Trq_Lim（N·m）须含零且不超出 Cur_Cmd_Cfg->Trq_Lim。
 * 给定配置在调用期间只读，不保存引用。其余约定同 Cur_Cmd_Gen_Step。 */
bool Cur_Cmd_Gen_Range_Step(const Struct_Mtr *Mtr, const Struct_Cur_Cmd_Cfg *Cur_Cmd_Cfg, Struct_Range Trq_Lim,
                            const Struct_Bridge Bridge[2], float Omega_Elec, float Theta_Elec, float Trq,
                            const Struct_Dq *Direct, Struct_Cur_Point *Out);

#endif
