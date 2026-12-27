/* SPDX-License-Identifier: Apache-2.0 */
#ifndef FLT_DIAG_H
#define FLT_DIAG_H

#include <stdbool.h>
#include <stdint.h>

/* 有效但既不动作也不健康表示回差。无效输入不提供健康证据。 */
typedef struct { bool is_Valid, is_Trip, is_Healthy; } Struct_Flt_Judge;
typedef struct {
    float Trip_Low, Release_Low, Release_High, Trip_High;
    bool is_Low_Inclusive, is_High_Inclusive;
} Struct_Flt_Window;
typedef struct { Struct_Flt_Judge Judge; bool is_Low, is_High; } Struct_Flt_Window_Result;
typedef enum { PE_BREAK, PE_HOLD, PE_NEW } Enum_Sample_Kind;
typedef enum { PE_TIMER_IDLE, PE_TIMER_ON, PE_TIMER_OFF } Enum_Flt_Timer;
typedef struct {
    Enum_Sample_Kind e_Kind;
    uint32_t Tick;
    bool is_Trip, is_Healthy, is_Detect, is_Recover, is_Gap_Pre, is_Force_Trip;
} Struct_Flt_Evidence;
typedef struct {
    bool is_Confirm, is_Release_OK;
    Enum_Flt_Timer e_Timer;
    uint32_t Start;
} Struct_Flt_Confirm;

/* 三个量同单位，阈值严格有序。窗口的两个恢复端点均包含。 */
Struct_Flt_Judge Flt_High(float Value, float Trip, float Release);
Struct_Flt_Judge Flt_Low(float Value, float Trip, float Release);
Struct_Flt_Window_Result Flt_Window(float Value, const Struct_Flt_Window *Window);
/* 同源 Tick，真实间隔小于一次回绕。每个测点独占零初始化状态。
 * 返回证据是否有效，无效时仍处理独立的瞬时命中。 */
bool Flt_Timeout(uint32_t Now, uint32_t Start, uint32_t Time_Lim);
bool Flt_Confirm_Step(Struct_Flt_Confirm *State, Struct_Flt_Evidence In, uint32_t On, uint32_t Off);
bool Flt_Latch(bool is_Old, bool is_Flt, bool is_Released, bool is_Authorized);

#endif
