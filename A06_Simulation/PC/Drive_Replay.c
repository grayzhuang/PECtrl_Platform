/* SPDX-License-Identifier: Apache-2.0 */
#include "Drive_Replay.h"
#include <math.h>

bool pe_replay_fields_valid(const double *u)
{
    return (u[8] == 0 || u[8] == 1) && u[9] >= 0 && u[9] <= 63 && u[9] == floor(u[9]) &&
           u[13] >= 0 && u[13] <= 3 && u[13] == floor(u[13]);
}

bool pe_replay_input(PeDriveRte *r, uint32_t k, const double *u, PeDriveInput *input)
{
    if (!pe_replay_fields_valid(u)) return false;
    const float volts[2] = {(float)u[11], (float)u[12]};
    PeDriveInput in = pe_pc_frame(r, k, k*r->active.config.period_us, volts, (uint16_t)u[13]);
    for (int i = 0; i < 6; ++i) in.phase.x[i] = (float)u[i];
    in.mechanical = (float)u[6];
    in.command.target = (float)u[7];
    in.command.enable = u[8] != 0;
    in.valid_mask = (uint16_t)u[9];
    if (u[10] != 0) {
        if (in.command.enable || k > (UINT32_MAX-2U)/2U) return false;
        PeCalibration q = {in.instance,2U*k+1U,in.version,true,PE_EDIT,
                           (float)u[10],r->active.config.kp,0};
        if (pe_calibrate(r,q) != PE_IDLE) return false;
        ++q.id;
        q.action = PE_APPLY;
        if (pe_calibrate(r,q) != PE_READY) return false;
    }
    *input = in;
    return true;
}

void pe_replay_output(const PeDriveRte *r, const PeDriveOutput *out, double *y)
{
    for (int i = 0; i < 6; ++i) y[i] = out->request.duty.x[i];
    Sim_Out_Write(r, out, y);
}

void Sim_Out_Write(const PeDriveRte *r, const PeDriveOutput *out, double *y)
{
    y[6] = !r->pwm.inhibited;
    for (int i = 0; i < 4; ++i) {
        y[7+i] = out->feedback.x[i];
        y[11+i] = r->drive.control.current.integral.x[i];
    }
    y[15] = out->faults;
    y[16] = r->active.version;
    y[17] = out->mode;
    y[18] = r->active.machine.resistance;
}

bool pe_replay_step(PeDriveRte *r, uint32_t k, const double *u, double *y)
{
    PeDriveInput in;
    if (!pe_replay_input(r, k, u, &in)) return false;
    PeWindowState w = pe_pc_window(&in);
    PeDriveOutput out;
    const PeStatus status = pe_rte_fast_step(r,&in,&w,&out);
    if (!pe_replay_status_ok(status)) return false;
    pe_replay_output(r, &out, y);
    return true;
}
