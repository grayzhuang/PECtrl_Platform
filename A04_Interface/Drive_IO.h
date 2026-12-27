/* SPDX-License-Identifier: Apache-2.0 */
#ifndef DRIVE_IO_H
#define DRIVE_IO_H

#include "DTP_Ctrl.h"
#include "Loop_IO.h"

typedef enum {
    PE_FAILURE = 0, PE_SLEEP = 1, PE_INIT = 2, PE_CALIB = 3,
    PE_STANDBY = 4, PE_RUN = 5, PE_BOOTSTRAP = 6
} Enum_Drive_Mode;
typedef enum { PE_GATE_OFF, PE_GATE_BOOT, PE_GATE_PWM } Enum_Gate;
typedef enum { PE_TORQUE, PE_SPEED, PE_DIRECT } Enum_Cmd_Src;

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

/* 事件与位置的时间戳统一使用 μs。 */
typedef struct {
    uint32_t Sequence, Time;
    uint16_t Owner;
    bool is_Valid, is_Enb, is_Rst, is_Direct_Authorized;
    Enum_Cmd_Src e_Src;
    float Target; /* 整机 N·m 或 r/min */
    Struct_Dq Direct;  /* 共模 A */
    Struct_Range Trq;
} Struct_Drive_Cmd;

typedef struct {
    uint32_t Pos_Time, Sample_Time[2], Load_Time, Center_Time[2];
    uint32_t Load_ID, Clk;
} Struct_Timing;

/* ADC 质量随本拍快照传递。低位起为 A B C U V W Idc1 Idc2，母线电压另用两位。
 * Ver 为独立的 ADC 配置版，零表示工程量直入。原码由本实例产品层保管。 */
enum { PE_ADC_MISSING = 1, PE_ADC_REFERENCE = 2, PE_ADC_FACTOR = 4 };
typedef struct {
    uint32_t Inst, Evt, Sample, Time, Ver;
    uint16_t Received_Mask, Sat_Mask, Low_Mask, High_Mask, Failed_Mask, Recovery_Mask;
    uint16_t Bus_Sat_Mask, Bus_Failed_Mask, Reason;
    bool is_Offs_Ready;
} Struct_ADC_Quality;

typedef struct {
    uint32_t Inst, Evt, Sample, Now, Ver;
    Struct_Timing Time;
    Struct_Drive_Cmd Cmd;
    Struct_Phs Phs;
    uint16_t Identity[6], Valid_Mask, Trip_Mask, Bus_Mask; /* 相号 0..5，低位在前 */
    float Dc_Bus_Volt_Meas[2]; /* ABC、UVW 母线采样值，V，有效性见 Bus_Mask */
    float Mech_Ang; /* 位置 rad，已校正机械零位 */
    bool is_Present, is_Pos_Valid, is_Self_Test_OK, is_Offs_OK, is_Inhibited;
    bool is_Rst_Authorized, is_Service_Released;
    uint32_t Bootstrap_ID; /* 两桥生效和退出凭据对应的请求号 */
    uint16_t Charging_Mask, Exited_Mask;
    Struct_ADC_Quality ADC;
} Struct_Drive_In;

typedef struct {
    uint32_t Inst, Evt, Ver, Load_ID, Clk;
    Enum_Gate e_Gate;
    bool is_Valid, is_Permit;
    Struct_Phs Duty;
    uint32_t Bootstrap_ID;
} Struct_Actuation;

#endif
