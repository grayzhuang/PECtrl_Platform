/* SPDX-License-Identifier: Apache-2.0 */
#ifndef BSW_SERVICE_H
#define BSW_SERVICE_H

#include "Drive_IO.h"

typedef struct {
    uint16_t max_code;
    float zero, scale; /* 原始码、每码工程量，允许负极性 */
} PeAdc;
typedef enum { PE_ADC_AUTO, PE_ADC_MANUAL } PeAdcSource;
typedef struct {
    PeAdcSource zero_source, gain_source;
    float zero_code, gain; /* 手动公共零码和无量纲倍率，不含八路传感器零偏 */
} PeAdcConfig;
typedef struct {
    PeAdcConfig config;
    float manual_scale;
    uint32_t version;
} PeAdcSetup;
typedef struct {
    uint16_t pin[10]; /* 电流八路、母线电压两路。地线、参考固定为结果 10、11 */
    PeRange action, recovery; /* V，动作有效区 (low,high]，恢复区 [low,high] */
} PeAdcBoard;
typedef struct {
    uint16_t raw[12]; /* 原始 ADCRESULT 顺序 */
    float volts[10], zero_code, gain, scale; /* 未裁剪电压，公共系数单位 V/码 */
    uint16_t manual; /* 位 0 手动零码，位 1 手动倍率 */
} PeAdcData;
/* 只在停机准备时检查设置。板级入口使用已核对的固定通道表，单帧失败仍交付原因。
 * 传入的质量对象已清零并写好本帧身份。返回电流可信掩码，母线另查 bus_failed。 */
bool pe_adc_prepare(const PeAdcConfig *config, uint32_t version, PeAdcSetup *out);
/* 电流窗只接收已换算的有限电压、有效通道位与板级映射。 */
bool pe_adc_current_window(const PeAdcBoard *board, float volts, uint16_t bit, PeAdcQuality *q);
uint16_t pe_adc_decode(const PeAdcBoard *board, const PeAdcSetup *setup,
                       PeAdcData *frame, PeAdcQuality *q);
/* 计数闭区间由最终周期与两桥 Duty 硬限确定。启动后只读，修改依赖须重新初始化。 */
typedef struct {
    uint16_t low[2], high[2];
} PePwmBounds;
typedef struct {
    uint16_t top, compare[6];
    bool inhibited; /* 普通 PWM 禁止命令，独立于片内强制和跳闸状态 */
    PePwmBounds bounds;
} PePwm;

/* 异常不写出工程量。 */
bool pe_adc_convert(uint16_t code, PeAdc calibration, float *value);
/* 仅适配已解码的双位电平。目标、整机限矩及来源须由上游显式映射。
 * 冲突时撤销有效位，调用者仍须把失效命令送往沿判定。 */
bool pe_command_pair(uint16_t enable, uint16_t reset, bool mapped, PeDriveCommand *command);
/* PWM 逻辑高有效。有限占空比按桥限幅，最近整数取整后限制在可用计数内。
 * 六相一次写出。非有限数、配置无解或没有许可时保留调用方原值。 */
bool pe_pwm_compare(const PeActuation *request, const PeBridge bridge[2],
                    uint16_t top, uint16_t compare[6]);

#endif
