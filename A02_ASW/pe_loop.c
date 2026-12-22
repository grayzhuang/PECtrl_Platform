/* SPDX-License-Identifier: Apache-2.0 */
#include "pe_loop.h"
#include "pe_pi.h"
#include <math.h>

PeOutput pe_loop_step(PeLoop *loop, const PeConfig *config, PeSample sample)
{
    PeOutput output = {0.0f, PE_DISABLED};
    if (sample.trip || !sample.valid ||
        !isfinite(sample.reference) || !isfinite(sample.feedback)) {
        loop->fault_latched = true;
    } else if (sample.reset && !sample.enable) {
        loop->fault_latched = false;
    }

    if (loop->fault_latched || !sample.enable) {
        loop->integral = 0.0f;
        output.mode = loop->fault_latched ? PE_FAULT : PE_DISABLED;
        return output;
    }

    const uint16_t valid = pe_pi_step(sample.reference - sample.feedback,
        config->kp, config->ki_ts, config->lower, config->upper,
        loop->integral, &output.command, &loop->integral);
    if (valid == 0U) {
        loop->fault_latched = true;
        output.mode = PE_FAULT;
        return output;
    }
    output.mode = PE_RUNNING;
    return output;
}
