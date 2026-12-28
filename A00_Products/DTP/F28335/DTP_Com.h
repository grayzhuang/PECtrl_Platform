/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file DTP_Com.h
 * @brief 双三相驱动的 CAN 命令接收、心跳监视与反馈组帧接口。
 */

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

/**
 * @brief 后台每次最多解码并发布一帧命令。
 *
 * @param[in,out]  Com  当前实例的命令、心跳与反馈交接状态
 *
 * @pre CAN 中断只写接收队列，本函数是唯一的后台消费者。
 * @post 上一条命令未被 PWM 中断取走时保留队列。格式错误或重复心跳只计数，不发布新命令。
 */
void DTP_Com_Rx_Step(Struct_DTP_Com *Com);

/**
 * @brief 在 PWM 拍首选择本地或 CAN 命令并更新复位授权。
 *
 * @param[in,out]  Com   当前实例的命令、心跳与反馈交接状态
 * @param[in]      Ovrd  本地命令覆盖字段
 * @param[in,out]  In    本拍整机输入快照
 * @param[in]      Raw   板级原码帧及采集状态
 * @param[in]      Cfg   产品原始配置
 *
 * @note CAN 心跳与本地覆盖选源分别处理。切换来源时清空旧命令，返回 CAN 后拒绝切换前收到的帧。
 * @post 是否收到新命令见 is_Drive_Cmd_New，载荷可用性另查 Drive_Cmd.is_Valid。
 */
void DTP_Com_Take(Struct_DTP_Com *Com, const volatile Struct_Drive_Cmd_Ovrd *Ovrd, Struct_Drive_In *In,
                  const Struct_F28335_Raw *Raw, const Struct_Drive_Cfg *Cfg);

/**
 * @brief 从 PWM 中断出口发布同拍的状态和示波快照。
 *
 * @param[in,out]  Com    当前实例的命令、心跳与反馈交接状态
 * @param[in]      In     本拍整机输入快照
 * @param[in]      Out    本拍模式、控制结果、执行请求与故障记录
 * @param[in]      State  本实例的整机运行与故障状态
 * @param[in]      Pos    旋变的 12 位机械位置码
 *
 * @pre 每个 100 μs 控制拍完成出口复核后调用一次。
 * @post 每 10 拍检查示波发布条件，每 100 拍更新状态心跳。待取组未消费时保留旧组并累计丢组数。
 * @see DTP_Com_Pack
 */
void DTP_Com_Publish(Struct_DTP_Com *Com, const Struct_Drive_In *In, const Struct_Drive_Out *Out,
                     const Struct_Drive_State *State, uint16_t Pos);

/**
 * @brief 将锁存故障、桥别和相别映射为反馈故障字。
 *
 * @param[in]  Flt  状态发布时冻结的分路故障证据
 *
 * @return 反馈帧的 32 位故障码，未定义位为零。
 */
uint32_t DTP_Flt_Code(const volatile Struct_DTP_Flt *Flt);

/**
 * @brief 后台将状态和示波快照编码为待发 CAN 数据。
 *
 * @param[in,out]  Com  当前实例的命令、心跳与反馈交接状态
 *
 * @pre 仅由发送后台写入 Tx。中断先完成快照内容，再发布就绪标志。
 * @post 总线离线或发送代次改变时作废旧组。Pending 仅表示等待提交给邮箱。
 */
void DTP_Com_Pack(Struct_DTP_Com *Com);

#endif
