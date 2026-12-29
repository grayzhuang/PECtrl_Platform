/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file BSW_Service.h
 * @brief ADC 码值换算、通道质量判定与六相 PWM 量化接口。
 */

#ifndef BSW_SERVICE_H
#define BSW_SERVICE_H

#include "Drive_IO.h"

typedef struct {
    uint16_t Max_Code;
    float Zero, Scale; /* 原始码、每码工程量，允许负极性 */
} Struct_ADC;
typedef enum { PE_ADC_AUTO, PE_ADC_MANUAL } Enum_ADC_Src;
typedef struct {
    Enum_ADC_Src e_Zero_Src, e_Gain_Src;
    float Zero_Code, Gain; /* 手动公共零码和无量纲倍率，不含八路传感器零偏 */
} Struct_ADC_Cfg;
typedef struct {
    Struct_ADC_Cfg Cfg;
    float Manual_Scale; /* 手动倍率对应的换算系数，V/码，仅手动增益路径使用。 */
    uint32_t Ver; /* 非零工作组版本，独立于控制参数版本。 */
} Struct_ADC_Setup;
typedef struct {
    uint16_t Pin[10]; /* 电流八路、母线电压两路。地线、参考固定为结果 10、11 */
    Struct_Range Action, Recovery; /* V，动作有效区 (Low,High]，恢复区 [Low,High] */
} Struct_ADC_Board;
typedef struct {
    uint16_t Raw[12]; /* ADCRESULT 顺序，0～9 经 Pin 映射，10 为地，11 为参考。 */
    float Volt[10], Zero_Code, Gain, Scale; /* 八路电流和两路母线的引脚电压（V）、零码、无量纲倍率、V/码。 */
    uint16_t Manual_Mask; /* 位 0 手动零码，位 1 手动倍率 */
} Struct_ADC_Data;

/**
 * @brief 校验零码和增益来源并构建 ADC 换算工作组。
 *
 * @param[in]   Cfg  零码、增益与两者的来源选择
 * @param[in]   Ver  待构建的非零版本号
 * @param[out]  Out  可供采集使用的换算参数和版本
 *
 * @retval true   换算参数已生成。
 * @retval false  地址、版本、来源或数值范围无效。
 *
 * @pre 在启动或停机准备期间调用，工作组发布后在采集期间只读。
 * @post 失败时保留原工作组。
 */
bool ADC_Prepare(const Struct_ADC_Cfg *Cfg, uint32_t Ver, Struct_ADC_Setup *Out);

/**
 * @brief 判断单路电流传感器的动作和恢复窗口。
 *
 * @param[in]      Board        板级通道映射和电压窗口
 * @param[in]      Volt         已换算的电流传感器引脚电压，V
 * @param[in]      Bit          当前电流通道对应的单比特掩码
 * @param[in,out]  ADC_Quality  本帧已初始化的通道质量与原因掩码
 *
 * @retval true   动作窗内且未饱和。
 * @retval false  电压越界或通道饱和。
 *
 * @pre 输入为已换算的有限电压，Bit 只标识当前通道。
 * @note 动作有效区不含下界、包含上界，恢复区包含两端。
 */
bool ADC_Cur_Window_Step(const Struct_ADC_Board *Board, float Volt, uint16_t Bit,
                         Struct_ADC_Quality *ADC_Quality);

/**
 * @brief 按地和参考读数解码通道电压并生成同帧质量证据。
 *
 * @param[in]      Board        板级通道映射和电压窗口
 * @param[in]      Setup        已生效的 ADC 零码与增益配置
 * @param[in,out]  Frame        输入 12 路原码，写回通道电压与本帧系数
 * @param[in,out]  ADC_Quality  本帧已初始化的通道质量与原因掩码
 *
 * @return 八路电流可信位掩码，母线质量另查 Bus_Failed_Mask 等标志。
 *
 * @pre 通道映射和工作组已经核准。调用方清空质量对象并写入本帧身份。
 * @post 参考异常时整组换算失败，即使采用手动参数也不沿用上拍系数。
 *       地码不低于参考码或参考达到满码时，十路电压和公共系数清零，原码与满码证据保留。
 */
uint16_t ADC_Decode(const Struct_ADC_Board *Board, const Struct_ADC_Setup *Setup, Struct_ADC_Data *Frame,
                    Struct_ADC_Quality *ADC_Quality);
/* 计数闭区间由最终周期与两桥 Duty 硬限确定。启动后只读，修改依赖须重新初始化。 */
typedef struct {
    uint16_t Low[2], High[2]; /* ABC、UVW 各自的最小和最大可用比较计数。 */
} Struct_PWM_Lim;
typedef struct {
    uint16_t Top, Cmp[6]; /* 载波计数上限与 ABCUVW 比较值。软件禁止时可能保留上拍计数。 */
    bool is_Inhibit_Cmd; /* 普通 PWM 禁止命令，独立于片内强制和跳闸状态 */
    Struct_PWM_Lim Lim;
} Struct_PWM;

/**
 * @brief 按通道零码和比例系数换算单个 ADC 读数。
 *
 * 异常不写出工程量。
 *
 * @param[in]   Code       通道原始采样码
 * @param[in]   ADC_Calib  原码上限、零码和每码工程量
 * @param[out]  Value      由通道标定决定单位的工程量
 *
 * @retval true   已写出有限的工程量。
 * @retval false  指针、原码、标定或结果无效，保留原输出。
 */
bool ADC_Convert(uint16_t Code, Struct_ADC ADC_Calib, float *Value);

/**
 * @brief 把获准的普通 PWM 请求量化为六相比较计数。
 *
 * 有限占空比先按桥裁剪，取最近整数后再限制到可用计数区间。
 *
 * @param[in]   Gate_Req  有效且获准的普通 PWM 请求及六相逻辑占空比
 * @param[in]   Bridge    按 ABC、UVW 排列的两桥约束
 * @param[in]   Top       PWM 周期寄存器的计数上限
 * @param[out]  Cmp       按 ABCUVW 顺序排列的六相比较计数
 *
 * @retval true   六相计数已写出。
 * @retval false  请求未获准、输入无效或某桥无可用计数。
 *
 * @post 任一相失败时保留六个旧值，调用方不得将旧值当作本拍有效命令。
 */
bool PWM_Cmp_Step(const Struct_Actuation *Gate_Req, const Struct_Bridge Bridge[2], uint16_t Top,
                  uint16_t Cmp[6]);

#endif
