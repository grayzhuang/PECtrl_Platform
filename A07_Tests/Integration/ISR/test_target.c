/* SPDX-License-Identifier: Apache-2.0 */
#include "pe_target.h"
#include "pe_drive_pc.h"
#include "pe_test.h"

static int clock_limits(void)
{
    PeTarget t;
    PeDriveConfig c = ProductConfig_Default();
    CHECK(pe_target_init(&t, &c) == PE_OK && t.tbprd == 7500 && t.rte.pwm.top == t.tbprd);
    c.period_us = 873;
    c.command_us = 10000;
    CHECK(pe_target_init(&t, &c) == PE_OK && t.tbprd == 65475U);
    c.period_us = 874;
    CHECK(pe_target_init(&t, &c) == PE_INVALID && !t.rte.initialized && t.tbprd == 0);
    CHECK(t.rte.pwm.inhibited && t.rte.drive.latched == PE_F_CONFIG);
    CHECK(pe_target_pwm_step(&t, 0, NULL) == PE_INVALID && !t.entries);
    c.period_us = UINT32_MAX;
    CHECK(pe_target_init(&t, &c) == PE_INVALID);
    c.period_us = 0;
    CHECK(pe_target_init(&t, &c) == PE_INVALID);
    return 0;
}

static int wait_and_trip(void)
{
    PeTarget t;
    const PeDriveConfig c = ProductConfig_Default();
    CHECK(pe_target_init(&t, &c) == PE_OK);
    for (uint32_t now = 0; now < 5000; now += 100) {
        CHECK(pe_target_pwm_step(&t, now, NULL) == PE_WAIT);
        CHECK(t.output.waiting && t.rte.pwm.inhibited && !t.rte.calls && !t.busy);
    }
    CHECK(pe_target_pwm_step(&t, 5000, NULL) == PE_REJECTED);
    CHECK(t.entries == 51 && !t.completed && t.output.faults == PE_F_FRAME);
    CHECK(t.rte.drive.first_event == 50 && !t.rte.calls && !t.rte.submissions);
    CHECK(pe_target_init(&t, &c) == PE_OK);
    PeDriveInput in = {.instance = 1, .version = 1, .service_released = true, .trip_mask = 2};
    CHECK(pe_target_pwm_step(&t, 0, &in) == PE_REJECTED);
    CHECK(t.output.faults == PE_F_TRIP && !t.rte.calls && !t.busy);
    CHECK(pe_target_init(&t, &c) == PE_OK);
    in = pe_pc_frame(&t.rte, 0, 0);
    in.version++;
    CHECK(pe_target_pwm_step(&t, 0, &in) == PE_REJECTED);
    CHECK(t.output.faults == PE_F_COMMAND && !t.rte.calls);
    return 0;
}

static int dispatch(void)
{
    PeTarget t;
    const PeDriveConfig c = ProductConfig_Default();
    CHECK(pe_target_init(&t, &c) == PE_OK);
    t.busy = true;
    t.input.event = 17;
    t.output.request.event = 17;
    t.output.request.valid = true;
    CHECK(pe_target_pwm_step(&t, 0, NULL) == PE_REJECTED);
    CHECK(t.busy && t.entries == 1 && t.reentries == 1 && !t.rte.calls);
    CHECK(t.input.event == 17 && t.output.request.event == 17 && t.output.request.valid);
    CHECK(pe_target_init(&t, &c) == PE_OK);
    for (uint32_t k = 0; k <= 4; ++k) {
        PeDriveInput in = pe_pc_frame(&t.rte, k, k*100);
        in.command.enable = k >= 3;
        CHECK(pe_target_pwm_step(&t, k*100, &in) == PE_OK);
        CHECK(t.entries == k+1 && t.completed == k+1 && t.rte.calls == k+1 && !t.busy);
        CHECK(!t.rte.submissions && !t.rte.pwm.written && !t.rte.pwm.accepted && t.rte.pwm.inhibited);
        if (k < 4) CHECK(!t.output.faults && !t.output.request.permit);
    }
    /* 注入完整帧并申请发波。保留计算结果，零可写通道必须整组拒绝。 */
    CHECK(t.output.request.permit && t.output.faults == PE_F_DRIVER);
    CHECK(t.output.mode == PE_FAILURE && t.rte.drive.first_event == 4);
    return 0;
}

int main(void)
{
    CHECK(!clock_limits());
    CHECK(!wait_and_trip());
    CHECK(!dispatch());
    return 0;
}
