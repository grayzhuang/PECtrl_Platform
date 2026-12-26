/* SPDX-License-Identifier: Apache-2.0 */
#ifndef PRODUCT_CONFIG_H
#define PRODUCT_CONFIG_H

#include "MtrParam.h"
#include "pe_command.h"

#ifndef CFG_MOTOR
#define CFG_MOTOR MTR_DTPPMSM_01
#endif

typedef struct {
    MtrId_t motor;
    uint32_t period_us, timeout_us, prediction_us, skew_us, command_us;
    uint16_t speed_div, speed_phase;
    float zero, max_step, speed_tau; /* 电角零偏 rad、机械步进上限 rad、滤波 s */
    float speed_kp, speed_ki, speed_rate, rpm_max; /* N·m/(r/min)、每秒积分、(r/min)/s、r/min */
    float torque_rate; /* N·m/s，0 表示本产品未选斜坡 */
    float release, sustained, instant, dc_high; /* A、A、A、V */
    uint32_t on_us, off_us;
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
    float period, speed_period, speed_ki_ts, alpha, shift;
    uint32_t version, derived_version; /* 仅完整构建成功后，两者才同版 */
} PeDriveParam;

/* 全部为 PC 合成配置。不能直接用于驱动功率级。 */
PeDriveConfig ProductConfig_Default(void);
bool AswParam_Build(const PeDriveConfig *config, uint32_t version, PeDriveParam *out);

#endif
