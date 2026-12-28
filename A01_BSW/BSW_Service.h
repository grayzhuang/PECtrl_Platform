/* SPDX-License-Identifier: Apache-2.0 */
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
    float Manual_Scale;
    uint32_t Ver;
} Struct_ADC_Setup;
typedef struct {
    uint16_t Pin[10]; /* 电流八路、母线电压两路。地线、参考固定为结果 10、11 */
    Struct_Range Action, Recovery; /* V，动作有效区 (Low,High]，恢复区 [Low,High] */
} Struct_ADC_Board;
typedef struct {
    uint16_t Raw[12]; /* 原始 ADCRESULT 顺序 */
    float Volt[10], Zero_Code, Gain, Scale; /* 未裁剪电压，公共系数单位 V/码 */
    uint16_t Manual_Mask; /* 位 0 手动零码，位 1 手动倍率 */
} Struct_ADC_Data;
/* 只在停机准备时检查设置。板级入口使用已核对的固定通道表，单帧失败仍交付原因。
 * 传入的质量对象已清零并写好本帧身份。返回电流可信掩码，母线另查 Bus_Failed_Mask。 */
bool ADC_Prepare(const Struct_ADC_Cfg *Cfg, uint32_t Ver, Struct_ADC_Setup *Out);
/* 电流窗只接收已换算的有限电压、有效通道位与板级映射。 */
bool ADC_Cur_Window_Step(const Struct_ADC_Board *Board, float Volt, uint16_t Bit,
                         Struct_ADC_Quality *ADC_Quality);
uint16_t ADC_Decode(const Struct_ADC_Board *Board, const Struct_ADC_Setup *Setup, Struct_ADC_Data *Frame,
                    Struct_ADC_Quality *ADC_Quality);
/* 计数闭区间由最终周期与两桥 Duty 硬限确定。启动后只读，修改依赖须重新初始化。 */
typedef struct {
    uint16_t Low[2], High[2];
} Struct_PWM_Lim;
typedef struct {
    uint16_t Top, Cmp[6];
    bool is_Inhibit_Cmd; /* 普通 PWM 禁止命令，独立于片内强制和跳闸状态 */
    Struct_PWM_Lim Lim;
} Struct_PWM;

/* 异常不写出工程量。 */
bool ADC_Convert(uint16_t Code, Struct_ADC ADC_Calib, float *Value);
/* 仅适配已解码的双位电平。目标、整机限矩及来源须由上游显式映射。
 * 冲突时撤销有效位，调用者仍须把失效命令送往沿判定。 */
bool Drive_Cmd_Pair_Step(uint16_t Enb_Mask, uint16_t Rst_Mask, bool is_Mapped, Struct_Drive_Cmd *Drive_Cmd);
/* PWM 逻辑高有效。有限占空比按桥限幅，最近整数取整后限制在可用计数内。
 * 六相一次写出。非有限数、配置无解或没有许可时保留调用方原值。 */
bool PWM_Cmp_Step(const Struct_Actuation *Gate_Req, const Struct_Bridge Bridge[2], uint16_t Top,
                  uint16_t Cmp[6]);

#endif
