/* SPDX-License-Identifier: Apache-2.0 */
#ifndef PE_FAULT_H
#define PE_FAULT_H

#include <stdbool.h>
#include <stdint.h>

/* 有效但既不动作也不健康表示回差。无效输入不提供健康证据。 */
typedef struct { bool valid, trip, healthy; } PeJudge;
typedef struct {
    float trip_low, release_low, release_high, trip_high;
    bool low_inclusive, high_inclusive;
} PeWindow;
typedef struct { PeJudge judge; bool low, high; } PeWindowResult;
typedef enum { PE_BREAK, PE_HOLD, PE_NEW } PeSampleKind;
typedef enum { PE_TIMER_IDLE, PE_TIMER_ON, PE_TIMER_OFF } PeTimer;
typedef struct {
    PeSampleKind kind;
    uint32_t tick;
    bool trip, healthy, detect, recover, gap_before, force_trip;
} PeEvidence;
typedef struct {
    bool confirmed, release_ok;
    PeTimer timer;
    uint32_t start;
} PeConfirm;

/* 三个量同单位，阈值严格有序。窗口的两个恢复端点均包含。 */
PeJudge pe_fault_high(float value, float trip, float release);
PeJudge pe_fault_low(float value, float trip, float release);
PeWindowResult pe_fault_window(float value, const PeWindow *window);
/* 同源 tick，真实间隔小于一次回绕。每个测点独占零初始化状态。
 * 返回证据是否有效，无效时仍处理独立的瞬时命中。 */
bool pe_fault_timeout(uint32_t now, uint32_t start, uint32_t limit);
bool pe_fault_confirm(PeConfirm *state, PeEvidence input, uint32_t on, uint32_t off);
bool pe_fault_latch(bool old, bool fault, bool released, bool authorized);

#endif
