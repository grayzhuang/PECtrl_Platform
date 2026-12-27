/* SPDX-License-Identifier: Apache-2.0 */
#include "Loop_Ctrl.h"
#include "PI_Reg.h"
#include <math.h>

PeStatus pe_asw_init(PeAsw *self, const PeConfig *config)
{
    if (!self) return PE_INVALID;
    const PeConfig c = config ? *config : (PeConfig){0};
    *self = (PeAsw){0};
    if (!isfinite(c.kp) || c.kp < 0 || !isfinite(c.ki_ts) || c.ki_ts < 0 ||
        !isfinite(c.lower) || !isfinite(c.upper) || c.lower >= c.upper) return PE_INVALID;
    self->config = c;
    self->initialized = true;
    return PE_OK;
}

PeStatus pe_asw_fast_step(PeAsw *self, const PeSample *input, PeOutput *output)
{
    if (!output) return PE_INVALID;
    if (!self || !self->initialized || !input) {
        *output = (PeOutput){0, PE_DISABLED};
        return PE_INVALID;
    }
    *output = pe_loop_step(&self->loop, &self->config, *input);
    return PE_OK;
}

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
