/* SPDX-License-Identifier: Apache-2.0 */
#include "Drive_PC.h"

PeDriveInput pe_pc_frame(const PeDriveRte *r, uint32_t event, uint32_t now,
                         const float Dc_Bus_Volt_Meas[2], uint16_t bus_mask)
{
    PeDriveInput in = {0};
    const PeDriveConfig *c = &r->active.config;
    in.instance = r->drive.instance;
    in.sample = in.event = event;
    in.now_us = now;
    in.version = r->active.version;
    in.time.position_us = now;
    in.time.sample_us[0] = in.time.sample_us[1] = now;
    in.time.load_us = now + c->period_us/2U;
    in.time.center_us[0] = in.time.center_us[1] = now + c->period_us;
    in.time.clock = r->clock;
    in.time.load_id = event + 1U;
    in.command.sequence = event;
    in.command.time_us = now;
    in.command.owner = 1;
    in.command.valid = true;
    in.command.source = PE_TORQUE;
    in.command.target = 1.2f;
    in.command.torque = c->search.torque;
    in.present = in.position_valid = in.self_test_ok = in.offsets_ok = true;
    in.inhibited = r->pwm.inhibited;
    in.service_released = true;
    in.valid_mask = 63;
    in.bus_mask = bus_mask;
    for (uint16_t i = 0; i < 6; ++i) in.identity[i] = i;
    in.Dc_Bus_Volt_Meas[0] = Dc_Bus_Volt_Meas[0];
    in.Dc_Bus_Volt_Meas[1] = Dc_Bus_Volt_Meas[1];
    return in;
}

PeWindowState pe_pc_window(const PeDriveInput *in)
{
    return (PeWindowState){.load_id = in->time.load_id, .clock = in->time.clock, .available_mask = 63};
}
