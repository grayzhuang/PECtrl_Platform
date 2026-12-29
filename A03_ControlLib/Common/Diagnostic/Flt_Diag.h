/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file Flt_Diag.h
 * @brief 阈值与窗口判定、故障确认计时和锁存接口。
 */

#ifndef FLT_DIAG_H
#define FLT_DIAG_H

#include <stdbool.h>
#include <stdint.h>

/* 有效但既不动作也不健康表示回差。无效输入不提供健康证据。 */
typedef struct { bool is_Valid, is_Trip, is_Healthy; } Struct_Flt_Judge;
typedef struct {
    float Trip_Low, Release_Low, Release_High, Trip_High;
    bool is_Low_Inclusive, is_High_Inclusive; /* 分别决定低侧和高侧动作是否包含等号，恢复窗始终含两端。 */
} Struct_Flt_Window;
typedef struct { Struct_Flt_Judge Judge; bool is_Low, is_High; } Struct_Flt_Window_Result;
/* BREAK 中断连续性，HOLD 沿用旧证据，NEW 才能以当前 Tick 确认计时到期。 */
typedef enum { PE_BREAK, PE_HOLD, PE_NEW } Enum_Sample_Kind;
/* 每测点共用一个计时起点，依次为未计时、动作计时、恢复计时。 */
typedef enum { PE_TIMER_IDLE, PE_TIMER_ON, PE_TIMER_OFF } Enum_Flt_Timer;
typedef struct {
    Enum_Sample_Kind e_Kind;
    uint32_t Tick; /* 新样本时标，与动作和恢复时限同单位，按无符号差计时。 */
    /* 前两项是互斥的样本判定。检测和恢复分别使能。Gap_Pre 先断开前段，强制动作优先。 */
    bool is_Trip, is_Healthy, is_Detect, is_Recover, is_Gap_Pre, is_Force_Trip;
} Struct_Flt_Evidence;
typedef struct {
    bool is_Confirm, is_Release_OK; /* 当前已确认动作、已具备恢复资格。解除整机锁存还需复位授权。 */
    Enum_Flt_Timer e_Timer;
    uint32_t Start; /* 仅计时中有效，切换动作与恢复方向时取当前新样本时标。 */
} Struct_Flt_Confirm;

/**
 * @brief 判断高限动作和低侧恢复，两个阈值均包含等号。
 *
 * @param[in]  Value    与动作、恢复阈值同单位的测量值
 * @param[in]  Trip     与被测量同单位的动作阈值
 * @param[in]  Release  低于动作阈值的恢复阈值
 *
 * @return 有效、动作和健康标志，回差区内后两项均为 false。
 */
Struct_Flt_Judge Flt_High(float Value, float Trip, float Release);

/**
 * @brief 判断低限动作和高侧恢复，两个阈值均包含等号。
 *
 * @param[in]  Value    与动作、恢复阈值同单位的测量值
 * @param[in]  Trip     与被测量同单位的动作阈值
 * @param[in]  Release  高于动作阈值的恢复阈值
 *
 * @return 有效、动作和健康标志，回差区内后两项均为 false。
 */
Struct_Flt_Judge Flt_Low(float Value, float Trip, float Release);

/**
 * @brief 按两端各自的包含规则判定越界，按闭区间判定恢复。
 *
 * @param[in]  Value   待判定的测量值
 * @param[in]  Window  动作窗、恢复窗和端点包含规则
 *
 * @return 综合判定和低侧、高侧越界标志。
 */
Struct_Flt_Window_Result Flt_Window(float Value, const Struct_Flt_Window *Window);

/**
 * @brief 判断同一时基上的计时间隔是否已到期。
 *
 * @param[in]  Now       与 Start 同源的当前时标
 * @param[in]  Start     计时起点，与当前时刻同源
 * @param[in]  Time_Lim  判定时限，与起始时标同单位
 *
 * @return 实际间隔达到或超过时限时为 true。
 *
 * @pre 实际间隔小于一次 32 位计数回绕。
 */
bool Flt_Timeout(uint32_t Now, uint32_t Start, uint32_t Time_Lim);

/**
 * @brief 按单测点的新样本、保持值或间断更新故障确认器。
 *
 * 动作和健康同时成立的证据按间断处理。只有新样本推进动作或恢复计时。
 *
 * @param[in,out]  State  本测点的确认计时与恢复状态
 * @param[in]      In     当前证据副本，含样本种类、动作与恢复条件及同源时标
 * @param[in]      On     动作确认时长，与证据 Tick 同单位
 * @param[in]      Off    恢复确认时长，与证据 Tick 同单位
 *
 * @retval true   接受新样本或保持证据。
 * @retval false  缺少状态或证据无效。
 *
 * @pre 每个测点独占一份零初始化状态，证据及确认时限使用同一时基。
 * @post 检查 State 中的 is_Confirm 与 is_Release_OK 判断动作和恢复。证据无效时强制动作仍可生效。
 */
bool Flt_Confirm_Step(Struct_Flt_Confirm *State, Struct_Flt_Evidence In, uint32_t On, uint32_t Off);

/**
 * @brief 优先锁存当前故障，仅在已恢复且获授权时解除旧锁存。
 *
 * @param[in]  is_Old         上一拍的故障锁存值
 * @param[in]  is_Flt         本拍是否出现故障
 * @param[in]  is_Released    故障源已满足恢复条件
 * @param[in]  is_Authorized  已获得清除锁存的授权
 *
 * @retval true   本拍结束时故障仍锁存。
 * @retval false  本拍结束时无锁存。
 */
bool Flt_Latch(bool is_Old, bool is_Flt, bool is_Released, bool is_Authorized);

#endif
