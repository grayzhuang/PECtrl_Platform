/* SPDX-License-Identifier: Apache-2.0 */
#ifndef PRODUCT_CFG_H
#define PRODUCT_CFG_H

#include "Mtr_Param.h"
#include "Cur_Cmd_Gen.h"

#ifndef CFG_MOTOR
#define CFG_MOTOR MTR_DTPPMSM_01
#endif

/* 两路母线共用同一组保护参数。零时长表示当前有效样本即可确认。 */
typedef struct {
    float Dc_Bus_Under_Volt, Dc_Bus_Over_Volt; /* V，动作包含等号 */
    uint32_t on_us, off_us; /* 动作及恢复确认时长，µs */
} PeCommonFltConfig;

typedef struct {
    float Dc_Bus_Volt_Min; /* V，仅供调制换算 */
} PeModConfig;

typedef struct {
    MtrId_t motor;
    uint32_t period_us, timeout_us, prediction_us, skew_us, command_us;
    uint16_t speed_div, speed_phase;
    float zero, max_step, speed_tau; /* 电角零偏 rad、机械步进上限 rad、滤波 s */
    float speed_kp, speed_ki, speed_rate, rpm_max; /* N·m/(r/min)、每秒积分、(r/min)/s、r/min */
    float torque_rate; /* N·m/s，0 表示本产品未选斜坡 */
    float release, sustained, instant; /* 相电流保护，A */
    uint32_t on_us, off_us;
    PeCommonFltConfig common_flt;
    PeModConfig mod;
    bool bootstrap;
    uint32_t charge_us, exit_us, total_us;
    PeBridge bridge[2];
    PeSearch search;
    PeAxes kp, ki; /* V/A、V/(A·s) */
    float voltage_max;
    bool decouple;
    uint32_t startup_timeout_us; /* Init、Calib 各自的期限，零沿用 timeout_us */
} PeDriveConfig;

typedef struct {
    PeDriveConfig config;
    PeMachine machine;
    PeCurrentGains gains;
    PeBaseLimits base;
    float speed_step, torque_step; /* 每次任务的斜坡步长，r/min、N·m */
    float sample_s, center_s; /* 本地原码相对位置锁存的预测时间，s */
    float period, speed_period, speed_ki_ts, alpha, shift;
    uint32_t version, derived_version; /* 仅完整构建成功后，两者才同版 */
} PeDriveParam;

/* 全部为 PC 合成配置。不能直接用于驱动功率级。 */
PeDriveConfig ProductConfig_Default(void);
bool AswParam_Build(const PeDriveConfig *config, uint32_t version, PeDriveParam *out);

#endif
