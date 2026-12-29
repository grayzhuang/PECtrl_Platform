/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file Drive_IO.h
 * @brief 双三相整机的输入快照、执行请求与事件时序类型。
 */

#ifndef DRIVE_IO_H
#define DRIVE_IO_H

#include "DTP_PMSM/DTP_PMSM_Ctrl.h"
#include "Loop_IO.h"

/* 整机运行阶段与门极请求分别传递。进入运行后仍可能等待首个有效控制量。 */
typedef enum {
    PE_FAILURE = 0, PE_SLEEP = 1, PE_INIT = 2, PE_ADC_CALIB = 3,
    PE_STANDBY = 4, PE_RUN = 5, PE_BOOTSTRAP = 6
} Enum_Drive_Mode;
typedef enum { PE_GATE_OFF, PE_GATE_BOOT, PE_GATE_PWM } Enum_Gate;
/* e_Src 选择载荷及其单位。e_Cmd_Input 标明命令从外部帧、CAN 或本地覆盖进入。 */
typedef enum { PE_TORQUE, PE_SPEED, PE_DIRECT } Enum_Drive_Cmd_Src;
typedef enum { PE_INPUT_OTHER, PE_INPUT_CAN, PE_INPUT_OVRD } Enum_Cmd_Input;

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

/* 事件与位置的时间戳统一使用 μs。 */
typedef struct {
    uint32_t Sequence, Time; /* 命令序号与命令时标，允许一条命令跨多个控制事件保持。 */
    uint16_t Owner; /* 命令所有者。使能与复位的低电平历史不能跨所有者沿用。 */
    bool is_Valid, is_Enb, is_Rst, is_Direct_Authorized; /* 载荷有效、使能、复位和直给电流授权分别判定。 */
    Enum_Drive_Cmd_Src e_Src;
    float Target; /* 整机 N·m 或 r/min */
    Struct_Dq Direct;  /* PE_DIRECT 下的共模 d、q 轴电流，A，仅获授权后使用 */
    Struct_Range Trq_Lim; /* 上位命令给出的整机转矩边界，N·m */
} Struct_Drive_Cmd;

typedef struct {
    /* 位置锁存、两桥采样、装载和作用中心时刻，桥序为 ABC、UVW。 */
    uint32_t Pos_Time, Sample_Time[2], Load_Time, Center_Time[2];
    uint32_t Load_ID, Clk; /* 装载编号与时钟域标识，均须和执行窗口匹配。 */
} Struct_Timing;

/* ADC 质量随本拍快照传递。低位起为 A B C U V W Idc1 Idc2，母线电压另用两位。
 * Ver 为独立的 ADC 配置版，零表示工程量直入。原码由本实例产品层保管。 */
enum { PE_ADC_MISSING = 1, PE_ADC_REFERENCE = 2, PE_ADC_FACTOR = 4 };
typedef struct {
    /* 质量记录与输入帧按实例、事件、样本和采样时刻配对，Ver 单独匹配 ADC 工作组。 */
    uint32_t Inst, Evt, Sample, Time, Ver;
    /* 接收、饱和、低侧、高侧、失败、进入恢复窗分别占用独立掩码。 */
    uint16_t Received_Mask, Sat_Mask, Low_Mask, High_Mask, Failed_Mask, Recovery_Mask;
    uint16_t Bus_Sat_Mask, Bus_Failed_Mask, Reason; /* 母线按 ABC、UVW 排位，Reason 记录缺帧、参考或系数异常。 */
    bool is_Offs_Ready; /* 采样时已具备工作零偏，本拍新完成的校零候选尚未提交。 */
} Struct_ADC_Quality;

typedef struct {
    /* 实例、控制事件、采样序号、当前时刻（μs）、活动参数版。缺帧时不能用事件号代替样本号。 */
    uint32_t Inst, Evt, Sample, Now, Ver;
    Struct_Timing Time;
    Struct_Drive_Cmd Drive_Cmd;
    /* 仅板端原码入口使用。New 表示 CAN 新交付或本地逐拍采样，合法性看 is_Valid。 */
    Enum_Cmd_Input e_Cmd_Input;
    bool is_Drive_Cmd_New, is_Heartbeat_Lost;
    Struct_Phs Cur_Phs_Meas; /* ABCUVW 六相瞬时电流，A，与相号及有效位逐项配对。 */
    uint16_t Identity[6], Cur_Phs_Valid_Mask; /* 相号 0..5，低位在前 */
    uint16_t Trip_Bridge_Mask, Dc_Bus_Volt_Valid_Mask; /* 位 0、1 对应 ABC、UVW */
    float Dc_Bus_Volt_Meas[2]; /* ABC、UVW 母线采样值，V，有效性见 Dc_Bus_Volt_Valid_Mask */
    float Theta_Mech; /* 位置 rad，已校正机械零位 */
    /* 帧存在与位置有效分别判断。is_PWM_Inhibited 为入口禁止反馈，不能从本拍请求推得。 */
    bool is_Present, is_Pos_Valid, is_Self_Test_OK, is_Offs_OK, is_PWM_Inhibited;
    bool is_Rst_Authorized, is_Service_Released; /* 复位操作授权和服务联锁释放证据。 */
    Struct_ADC_Quality ADC;
} Struct_Drive_In;

typedef struct {
    uint32_t Inst, Evt, Ver, Load_ID, Clk; /* 请求对应的实例、事件、参数版、装载编号与时钟域。 */
    Enum_Gate e_Gate;
    bool is_Valid, is_Permit; /* 依次为请求有效标志和软件许可。板级输出仍取决于窗口、禁止命令和出口跳闸复核。 */
    Struct_Phs Duty; /* 普通 PWM 请求的六相逻辑占空比，按 ABCUVW 排列，尚未量化为计数。 */
} Struct_Actuation;

#endif
