/* SPDX-License-Identifier: Apache-2.0 */
#ifndef PE_DRIVE_IO_H
#define PE_DRIVE_IO_H

#include "pe_dtp.h"
#include "pe_io.h"

typedef enum {
    PE_FAILURE = 0, PE_SLEEP = 1, PE_INIT = 2, PE_CALIB = 3,
    PE_STANDBY = 4, PE_RUN = 5, PE_BOOTSTRAP = 6
} PeDriveMode;
typedef enum { PE_GATE_OFF, PE_GATE_BOOT, PE_GATE_PWM } PeGate;
typedef enum { PE_TORQUE, PE_SPEED, PE_DIRECT } PeSource;

/* 故障字只表示本软件的判据。硬件反馈由集成层单独提供。 */
#define PE_F_TRIP       (1UL << 0)
#define PE_F_SENSOR     (1UL << 1)
#define PE_F_PHASE      (1UL << 2)
#define PE_F_CONTROL    (1UL << 4)
#define PE_F_BUS        (1UL << 5)
#define PE_F_OVER       (1UL << 6)
#define PE_F_UNDER      (1UL << 7)
#define PE_F_MOTION     (1UL << 8)
#define PE_F_SPEED      (1UL << 9)
#define PE_F_SERVICE    (1UL << 10)
#define PE_F_CONFIG     (1UL << 12)
#define PE_F_FRAME      (1UL << 13)
#define PE_F_TIMEOUT    (1UL << 14)
#define PE_F_LINK       (1UL << 15)
#define PE_F_COMMAND    (1UL << 16)
#define PE_F_DRIVER     (1UL << 17)
#define PE_F_DEADLINE   (1UL << 18)

typedef struct {
    uint32_t sequence, time_us;
    uint16_t owner;
    bool valid, enable, reset, direct_authorized;
    PeSource source;
    float target; /* 整机 N·m 或 r/min */
    PeDq direct;  /* 共模 A */
    PeRange torque;
} PeDriveCommand;

typedef struct {
    uint32_t position_us, sample_us[2], load_us, center_us[2];
    uint32_t load_id, clock;
} PeTiming;

/* ADC 质量随本拍快照传递。低位起为 A B C U V W Idc1 Idc2，母线电压另用两位。
 * version 为独立的 ADC 配置版，零表示工程量直入。原码由本实例产品层保管。 */
enum { PE_ADC_MISSING = 1, PE_ADC_REFERENCE = 2, PE_ADC_FACTOR = 4 };
typedef struct {
    uint32_t instance, event, sample, time_us, version;
    uint16_t received, saturated, low, high, failed, recovery;
    uint16_t bus_saturated, bus_failed, reason;
    bool offsets_ready;
} PeAdcQuality;

typedef struct {
    uint32_t instance, event, sample, now_us, version;
    PeTiming time;
    PeDriveCommand command;
    PePhases phase;
    uint16_t identity[6], valid_mask, trip_mask, bus_mask; /* 相号 0..5，低位在前 */
    float dc[2], mechanical; /* V，位置 rad，已校正机械零位 */
    bool present, position_valid, self_test_ok, offsets_ok, inhibited;
    bool reset_authorized, service_released;
    uint32_t bootstrap_id; /* 两桥生效和退出凭据对应的请求号 */
    uint16_t charging_mask, exited_mask;
    PeAdcQuality adc;
} PeDriveInput;

typedef struct {
    uint32_t instance, event, version, load_id, clock;
    PeGate gate;
    bool valid, permit;
    PePhases duty;
    uint32_t bootstrap_id;
} PeActuation;

#endif
