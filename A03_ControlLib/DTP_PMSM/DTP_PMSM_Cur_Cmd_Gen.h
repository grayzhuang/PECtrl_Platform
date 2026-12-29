/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file DTP_PMSM_Cur_Cmd_Gen.h
 * @brief 双三相电机的转矩换算、四轴电流限幅与谐波注入接口。
 */

#ifndef DTP_PMSM_CUR_CMD_GEN_H
#define DTP_PMSM_CUR_CMD_GEN_H

#include "DTP_PMSM_Ctrl.h"

#define PE_MAX_HARMONICS 4
typedef struct { int16_t Order; float Amplitude, Theta_Offs; } Struct_Harm;
typedef struct {
    Struct_Range Trq_Lim; /* 整机 N·m，必须含零 */
    float Min_Dx, Trq_Factor_Min; /* 最小直轴 A，最小正转矩系数 N·m/A */
    Struct_Harm Harm[PE_MAX_HARMONICS]; /* 同步系阶次、峰值 A、相位 rad */
    uint16_t Harm_Cnt; /* 只读取数组前 Harm_Cnt 项。零表示不启用谐波注入。 */
    float Harm_Omega_Elec_Max; /* 已验证的最大电角速度绝对值 rad/s */
} Struct_Cur_Cmd_Cfg;

/* 整拍随参数版发布的给定与调制约束。 */
typedef struct { float Width, Mid; } Struct_Duty_Window; /* 对应桥占空比硬限的宽度和中点，均无量纲。 */
typedef struct {
    float Trq_Factor_Zero_Dx, Cur_Peak_Max; /* 零直轴转矩系数 N·m/A，两桥较小峰值 A */
    Struct_Duty_Window Duty[2]; /* 分别绑定 ABC、UVW 桥，不能跨桥复用另一组硬限。 */
} Struct_Base_Lim;
typedef struct {
    Struct_Axes Cur; /* 最终共差模四轴电流给定，峰值基准，A。 */
    float Trq_Est, Trq_Factor; /* 最终整机转矩估计（N·m）和当前共模直轴下的转矩系数（N·m/A）。 */
    bool is_Derated, is_Injection_Removed; /* 基波给定受限与整组差模注入撤销分别记录。 */
} Struct_Cur_Point;

/**
 * @brief 核对限矩、直轴下限、最小转矩系数和启用的谐波项。
 *
 * @param[in]  Cur_Cmd_Cfg  转矩范围、直轴约束与谐波配置
 *
 * @return 静态给定配置有效时为 true。
 */
bool Cur_Cmd_Cfg_Valid(const Struct_Cur_Cmd_Cfg *Cur_Cmd_Cfg);

/**
 * @brief 根据四轴电流及电机参数估算总转矩。
 *
 * @param[in]  Mtr  共差模基准下的电机参数
 * @param[in]  Cur  共差模四轴电流，A
 *
 * @return 转矩估计值，N·m，电机参数无效时为 NaN。
 */
float Trq_Est_Step(const Struct_Mtr *Mtr, Struct_Axes Cur);

/**
 * @brief 在双桥电流和整机转矩约束下生成共差模四轴给定。
 *
 * 转矩模式以零直轴电流换算交轴电流，谐波候选越界时保留基波。
 * 直给模式先限直轴，再按剩余电流裕量和转矩范围限制交轴，不叠加谐波。
 *
 * @param[in]   Mtr          共差模基准下的电机参数
 * @param[in]   Cur_Cmd_Cfg  转矩范围、直轴约束与谐波配置
 * @param[in]   Trq_Lim      本拍含零的有效转矩区间，N·m
 * @param[in]   Bridge       两桥电流峰值约束，A，顺序为 ABC、UVW
 * @param[in]   Omega_Elec   电角速度，rad/s
 * @param[in]   Theta_Elec   电角，rad，绝对值不超过 128 周，直给路径也检查此范围
 * @param[in]   Trq          整机转矩请求，N·m，直给时忽略
 * @param[in]   Direct       共模 dq 电流给定，A，NULL 表示转矩模式
 * @param[out]  Out          四轴电流、估计转矩与降额标志
 *
 * @retval true   已生成给定，包括正常限幅和撤销谐波注入。
 * @retval false  输入、配置或转矩系数不满足求解条件。
 *
 * @pre 输入与输出分离。Direct 非空时，调用方已完成直给授权。
 * @pre Trq_Lim 须含零且位于配置范围内，使用完整范围时传入 Cur_Cmd_Cfg->Trq_Lim。
 * @post 失败时不写 Out。成功时检查 is_Derated 和 is_Injection_Removed 区分降额与撤销注入。
 * @note 不保存输入引用。电压限制由后续调节和分桥调制处理。
 */
bool Cur_Cmd_Gen_Range_Step(const Struct_Mtr *Mtr, const Struct_Cur_Cmd_Cfg *Cur_Cmd_Cfg, Struct_Range Trq_Lim,
                            const Struct_Bridge Bridge[2], float Omega_Elec, float Theta_Elec, float Trq,
                            const Struct_Dq *Direct, Struct_Cur_Point *Out);

#endif
