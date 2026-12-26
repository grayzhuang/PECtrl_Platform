/* SPDX-License-Identifier: Apache-2.0 */
#include "pe_services_internal.h"
#include <math.h>

bool pe_command_pair(uint16_t enable, uint16_t reset, bool mapped, PeDriveCommand *cmd)
{
    if (!cmd) return false;
    const bool valid = cmd->valid && mapped && (enable == 0 || enable == 3) &&
        (reset == 0 || reset == 3) && !(enable && reset) &&
        (cmd->source == PE_TORQUE || cmd->source == PE_SPEED) &&
        isfinite(cmd->target) && pe_in_range(0, cmd->torque) &&
        (!enable || cmd->torque.low != cmd->torque.high);
    cmd->valid = valid;
    cmd->enable = valid && enable == 3;
    cmd->reset = valid && reset == 3;
    return valid;
}

bool pe_adc_convert(uint16_t code, PeAdc cal, float *value)
{
    if (!value || !cal.max_code || code > cal.max_code ||
        !pe_in_range(cal.zero, (PeRange){0, (float)cal.max_code}) ||
        !isfinite(cal.scale) || cal.scale == 0) return false;
    const float result = ((float)code - cal.zero)*cal.scale;
    if (!isfinite(result)) return false;
    *value = result;
    return true;
}

bool pe_pwm_compare(const PeActuation *r, const PeBridge bridge[2],
                    uint16_t top, uint16_t compare[6])
{
    if (!bridge || !pe_bridge_valid(&bridge[0]) || !pe_bridge_valid(&bridge[1])) return false;
    return pe_pwm_compare_prepared(r, bridge, top, compare);
}

bool pe_pwm_compare_prepared(const PeActuation *r, const PeBridge bridge[2],
                             uint16_t top, uint16_t compare[6])
{
    uint16_t next[6];
    if (!r || !compare || !bridge || !top || !r->valid || !r->permit ||
        r->gate != PE_GATE_PWM) return false;
    for (unsigned j = 0; j < 2; ++j) {
        const PeBridge *b = &bridge[j];
        for (unsigned k = 0; k < 3; ++k) {
            const unsigned i = 3U*j + k;
            const float x = r->duty.x[i];
            /* 有限闭区间。先拒绝 NaN 和越界请求，再作与原式相同的量化回读。 */
            if (!(x >= b->duty.low && x <= b->duty.high)) return false;
            next[i] = (uint16_t)floorf(x*top + 0.5f);
            const float actual = (float)next[i]/top;
            if (!(actual >= b->duty.low && actual <= b->duty.high)) return false;
        }
    }
    for (int i = 0; i < 6; ++i) compare[i] = next[i];
    return true;
}
