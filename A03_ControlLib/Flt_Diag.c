/* SPDX-License-Identifier: Apache-2.0 */
#include "Flt_Diag_Internal.h"
#include <math.h>

PeJudge pe_fault_high(float value, float trip, float release)
{
    const bool ok = isfinite(value) && isfinite(trip) && isfinite(release) && release < trip;
    return (PeJudge){ok, ok && value >= trip, ok && value <= release};
}

PeJudge pe_fault_low(float value, float trip, float release)
{
    return pe_fault_high(-value, -trip, -release);
}

PeWindowResult pe_fault_window(float value, const PeWindow *p)
{
    PeWindowResult result = {0};
    if (!p || !isfinite(value) || !isfinite(p->trip_low) || !isfinite(p->trip_high) ||
        !(p->trip_low < p->release_low && p->release_low < p->release_high &&
          p->release_high < p->trip_high)) return result;

    result.low = p->low_inclusive ? value <= p->trip_low : value < p->trip_low;
    result.high = p->high_inclusive ? value >= p->trip_high : value > p->trip_high;
    result.judge = (PeJudge){true, result.low || result.high,
                             value >= p->release_low && value <= p->release_high};
    return result;
}

bool pe_fault_timeout(uint32_t now, uint32_t start, uint32_t limit)
{
    return (uint32_t)(now - start) >= limit;
}

bool pe_fault_confirm(PeConfirm *state, PeEvidence in, uint32_t on, uint32_t off)
{
    if (!state) return false;
    if (in.trip && in.healthy) in.kind = PE_BREAK;
    return Flt_Prot_Step(state, &in, on, off);
}

bool Flt_Prot_Step(PeConfirm *state, const PeEvidence *input, uint32_t on, uint32_t off)
{
    PeConfirm next = *state;
    const bool valid = input->kind == PE_NEW || input->kind == PE_HOLD;
    if (input->force_trip || !valid || input->gap_before) {
        next.timer = PE_TIMER_IDLE;
        next.release_ok = false;
        if (input->force_trip) next.confirmed = true;
    }
    if (valid && !input->force_trip) {
        if (!input->recover) next.release_ok = false;
        if ((!input->detect && next.timer == PE_TIMER_ON) ||
            (!input->recover && next.timer == PE_TIMER_OFF)) next.timer = PE_TIMER_IDLE;

        /* 保持值不提供新的时间证据。改变方向后从零计时。 */
        if (input->kind == PE_NEW) {
            if (!input->healthy) next.release_ok = false;
            PeTimer timer = PE_TIMER_IDLE;
            if (input->trip && input->detect && !next.confirmed) timer = PE_TIMER_ON;
            if (input->healthy && input->recover && !next.release_ok) timer = PE_TIMER_OFF;
            if (next.timer != timer) next.start = input->tick;
            next.timer = timer;
            if (timer != PE_TIMER_IDLE &&
                pe_fault_timeout(input->tick, next.start, timer == PE_TIMER_ON ? on : off)) {
                next.confirmed = timer == PE_TIMER_ON;
                next.release_ok = timer == PE_TIMER_OFF;
                next.timer = PE_TIMER_IDLE;
            }
        }
    }
    *state = next;
    return valid;
}

bool pe_fault_latch(bool old, bool fault, bool released, bool authorized)
{
    return fault || (old && !(released && authorized));
}
