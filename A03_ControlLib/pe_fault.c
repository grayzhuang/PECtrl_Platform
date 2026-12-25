/* SPDX-License-Identifier: Apache-2.0 */
#include "pe_fault.h"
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
    PeConfirm next = *state;
    const bool valid = (in.kind == PE_NEW || in.kind == PE_HOLD) && !(in.trip && in.healthy);
    if (in.force_trip || !valid || in.gap_before) {
        next.timer = PE_TIMER_IDLE;
        next.release_ok = false;
        if (in.force_trip) next.confirmed = true;
    }
    if (valid && !in.force_trip) {
        if (!in.recover) next.release_ok = false;
        if ((!in.detect && next.timer == PE_TIMER_ON) ||
            (!in.recover && next.timer == PE_TIMER_OFF)) next.timer = PE_TIMER_IDLE;

        /* 保持值不提供新的时间证据。改变方向后从零计时。 */
        if (in.kind == PE_NEW) {
            if (!in.healthy) next.release_ok = false;
            PeTimer timer = PE_TIMER_IDLE;
            if (in.trip && in.detect && !next.confirmed) timer = PE_TIMER_ON;
            if (in.healthy && in.recover && !next.release_ok) timer = PE_TIMER_OFF;
            if (next.timer != timer) next.start = in.tick;
            next.timer = timer;
            if (timer != PE_TIMER_IDLE &&
                pe_fault_timeout(in.tick, next.start, timer == PE_TIMER_ON ? on : off)) {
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
