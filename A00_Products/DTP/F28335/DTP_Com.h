/* SPDX-License-Identifier: Apache-2.0 */
#ifndef DTP_COM_H
#define DTP_COM_H

#include "Drive_Ctrl.h"
#include "Drivers/F28335/F28335_Drv.h"

#define PE_HEARTBEAT_US 200000UL

typedef struct {
    float Target; /* 整机 N·m 或机械 r/min */
    Enum_Drive_Cmd_Src e_Src;
    bool is_Enb, is_Rst;
} Struct_DTP_Request;

/* CCS 编辑 Target.Drive_Cmd_Ovrd。每拍独立取字段，只读当前模式的给定。 */
typedef struct {
    bool enb;                   /* 命令源选择，false 选 CAN，true 选本地 */
    bool is_Enb;                /* 本地电机使能请求，启动需同源新上升沿 */
    bool is_Rst;                /* 本地软件复位请求 */
    Enum_Drive_Cmd_Src e_Src;   /* PE_TORQUE 或 PE_SPEED */
    float Trq_Target;           /* PE_TORQUE 使用的整机转矩，N·m */
    float Spd_Target;           /* PE_SPEED 使用的机械转速，r/min */
} Struct_Drive_Cmd_Ovrd;

typedef struct {
    Struct_DTP_Request Request;
    uint32_t Rx_us;
    uint16_t Heartbeat;
    bool is_Scope, is_Ready;
} Struct_CAN_Cmd;

typedef struct {
    uint32_t Flt;
    uint16_t Trip, Bus, Bad, Over;
} Struct_DTP_Flt;
typedef struct {
    Struct_DTP_Flt Fault;
    float Bus[2], Theta_Mech, Spd;
    Struct_Phs Cur;
    uint16_t Bus_Valid, Heartbeat, Mode;
    bool is_Motor, is_Ready;
} Struct_DTP_Status;
typedef struct {
    Struct_Axes Fbk, Cmd;
    float Cur[3], Theta_Elec, Omega_Elec, Spd_Cmd, Spd;
    uint16_t Pos, Mode;
    bool is_Ready;
} Struct_DTP_Scope;
typedef struct {
    Struct_CAN_Data Data[PE_CAN_COUNT];
    uint16_t Pending, Epoch;
    uint32_t Saturated;
} Struct_DTP_Tx;
typedef struct {
    /* 单写单读。三个方向均先写完整内容，最后写 16 位索引或就绪位。 */
    volatile Struct_CAN_FIFO Rx;
    volatile Struct_CAN_Cmd Cmd;
    volatile Struct_DTP_Status Status;
    volatile Struct_DTP_Scope Scope;
    volatile uint16_t Tx_Epoch;
    volatile bool is_Bus_Off, is_Scope;
    Struct_DTP_Tx Tx; /* 仅后台 */
    uint32_t Rejected, Duplicate, Tx_Dropped, Bus_Off_Cnt, Lost_Cnt;
    uint32_t Now, Calib_us, Last_us, Lost_us, Select_us;
    volatile uint16_t Last_HB;
    uint16_t DSP_HB, Ticks;
    volatile bool is_Seen;
    bool is_Calibrated, is_Lost, is_Switched;
} Struct_DTP_Com;

void DTP_Com_Rx_Step(Struct_DTP_Com *Com);
void DTP_Com_Take(Struct_DTP_Com *Com, const volatile Struct_Drive_Cmd_Ovrd *Ovrd, Struct_Drive_In *In,
                  const Struct_F28335_Raw *Raw, const Struct_Drive_Cfg *Cfg);
void DTP_Com_Publish(Struct_DTP_Com *Com, const Struct_Drive_In *In, const Struct_Drive_Out *Out,
                     const Struct_Drive_State *State, uint16_t Pos);
uint32_t DTP_Flt_Code(const volatile Struct_DTP_Flt *Flt);
void DTP_Com_Pack(Struct_DTP_Com *Com);

#endif
