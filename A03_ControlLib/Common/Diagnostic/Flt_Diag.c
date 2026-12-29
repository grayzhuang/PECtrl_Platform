/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file Flt_Diag.c
 * @brief 阈值与窗口判定、故障确认计时和锁存。
 */

#include "Flt_Diag_Internal.h"
#include <math.h>

/** @brief 先检查三项有限且恢复阈值较低，再独立判断动作和健康。 */
Struct_Flt_Judge Flt_High(float Value, float Trip, float Release)
{
    const bool is_OK = isfinite(Value) && isfinite(Trip) && isfinite(Release) && Release < Trip;
    return (Struct_Flt_Judge){is_OK, is_OK && Value >= Trip, is_OK && Value <= Release};
}

/** @brief 同时取反测量值和两个阈值，复用高限判定的端点规则。 */
Struct_Flt_Judge Flt_Low(float Value, float Trip, float Release)
{
    return Flt_High(-Value, -Trip, -Release);
}

/** @brief 先验证内外窗口严格嵌套，再按两侧各自的端点规则记录越界方向。 */
Struct_Flt_Window_Result Flt_Window(float Value, const Struct_Flt_Window *Window)
{
    Struct_Flt_Window_Result Result = {0};
    if (!Window || !isfinite(Value) || !isfinite(Window->Trip_Low) || !isfinite(Window->Trip_High) ||
        !(Window->Trip_Low < Window->Release_Low && Window->Release_Low < Window->Release_High &&
          Window->Release_High < Window->Trip_High)) return Result;

    Result.is_Low = Window->is_Low_Inclusive ? Value <= Window->Trip_Low : Value < Window->Trip_Low;
    Result.is_High = Window->is_High_Inclusive ? Value >= Window->Trip_High : Value > Window->Trip_High;
    Result.Judge = (Struct_Flt_Judge){true, Result.is_Low || Result.is_High,
                             Value >= Window->Release_Low && Value <= Window->Release_High};
    return Result;
}

/** @brief 用无符号减法处理一次计数回绕，到达截止值即到期。 */
bool Flt_Timeout(uint32_t Now, uint32_t Start, uint32_t Time_Lim)
{
    return (uint32_t)(Now - Start) >= Time_Lim;
}

/** @brief 在证据副本上处理矛盾标志，保留强制动作交给保护内核。 */
bool Flt_Confirm_Step(Struct_Flt_Confirm *State, Struct_Flt_Evidence In, uint32_t On, uint32_t Off)
{
    if (!State) return false;
    if (In.is_Trip && In.is_Healthy) In.e_Kind = PE_BREAK;
    return Flt_Prot_Step(State, &In, On, Off);
}

/** @brief 先用间断或强制动作打断旧计时，再由新样本选择动作或恢复方向，达到时限即提交。 */
bool Flt_Prot_Step(Struct_Flt_Confirm *State, const Struct_Flt_Evidence *In, uint32_t On, uint32_t Off)
{
    Struct_Flt_Confirm Next = *State;
    const bool is_Valid = In->e_Kind == PE_NEW || In->e_Kind == PE_HOLD;
    if (In->is_Force_Trip || !is_Valid || In->is_Gap_Pre) {
        Next.e_Timer = PE_TIMER_IDLE;
        Next.is_Release_OK = false;
        if (In->is_Force_Trip) Next.is_Confirm = true;
    }
    if (is_Valid && !In->is_Force_Trip) {
        if (!In->is_Recover) Next.is_Release_OK = false;
        if ((!In->is_Detect && Next.e_Timer == PE_TIMER_ON) ||
            (!In->is_Recover && Next.e_Timer == PE_TIMER_OFF)) Next.e_Timer = PE_TIMER_IDLE;

        /* 保持值不提供新的时间证据。改变方向后从零计时。 */
        if (In->e_Kind == PE_NEW) {
            if (!In->is_Healthy) Next.is_Release_OK = false;
            Enum_Flt_Timer e_Timer = PE_TIMER_IDLE;
            if (In->is_Trip && In->is_Detect && !Next.is_Confirm) e_Timer = PE_TIMER_ON;
            if (In->is_Healthy && In->is_Recover && !Next.is_Release_OK) e_Timer = PE_TIMER_OFF;
            if (Next.e_Timer != e_Timer) Next.Start = In->Tick;
            Next.e_Timer = e_Timer;
            if (e_Timer != PE_TIMER_IDLE &&
                Flt_Timeout(In->Tick, Next.Start, e_Timer == PE_TIMER_ON ? On : Off)) {
                Next.is_Confirm = e_Timer == PE_TIMER_ON;
                Next.is_Release_OK = e_Timer == PE_TIMER_OFF;
                Next.e_Timer = PE_TIMER_IDLE;
            }
        }
    }
    *State = Next;
    return is_Valid;
}

/** @brief 清除条件只作用于历史锁存，当前故障始终优先。 */
bool Flt_Latch(bool is_Old, bool is_Flt, bool is_Released, bool is_Authorized)
{
    return is_Flt || (is_Old && !(is_Released && is_Authorized));
}
