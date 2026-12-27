/* SPDX-License-Identifier: Apache-2.0 */
#include <string.h>
#include "F28335_Target.h"
#include "Drive_PC.h"
#include "BSW_Service_Internal.h"
#include "Test_Intf.h"

static const float test_bus[2] = {48,48};

static int clock_limits(void)
{
    PeTarget t;
    PeDriveConfig c = ProductConfig_Default();
    CHECK(pe_target_init(&t, &c) == PE_OK && t.tbprd == 7500 && t.rte.pwm.top == t.tbprd);
    c.period_us = 873;
    c.command_us = 10000;
    CHECK(pe_target_init(&t, &c) == PE_OK && t.tbprd == 65475U);
    CHECK(t.rte.pwm.bounds.low[0]==6548 && t.rte.pwm.bounds.high[0]==58927);
    c.period_us = 874;
    CHECK(pe_target_init(&t, &c) == PE_INVALID && !t.rte.initialized && t.tbprd == 0);
    CHECK(t.rte.pwm.inhibited && t.rte.drive.latched == PE_F_CONFIG);
    CHECK(pe_target_pwm_step(&t, 0, NULL) == PE_INVALID && !t.entries);
    c.period_us = UINT32_MAX;
    CHECK(pe_target_init(&t, &c) == PE_INVALID);
    c.period_us = 0;
    CHECK(pe_target_init(&t, &c) == PE_INVALID);
    CHECK(pe_target_init(NULL,&c)==PE_INVALID);
    CHECK(pe_target_init(&t,NULL)==PE_INVALID && t.rte.pwm.inhibited);
    c=ProductConfig_Default(); c.startup_timeout_us=180000;
    CHECK(pe_target_init(&t,&c)==PE_OK && t.rte.active.config.startup_timeout_us==180000);
    CHECK(pe_target_pwm_step(NULL,0,NULL)==PE_INVALID);
    CHECK(pe_target_io_step(&t,NULL)==PE_INVALID);
    return 0;
}

/* 同一窄区间在两种计数周期下恰有一方可用，防止按默认周期提前判空。 */
static int pwm_periods(void)
{
    PeTarget t;
    PeDriveRte r;
    PeDriveConfig c=ProductConfig_Default();
    for (int j=0; j<2; ++j) {
        c=ProductConfig_Default();
        c.bridge[j].duty=(PeRange){0.10013f,0.10014f};
        CHECK(pe_target_init(&t,&c)==PE_OK && t.tbprd==7500);
        CHECK(t.rte.pwm.bounds.low[j]==751 && t.rte.pwm.bounds.high[j]==751);
        CHECK(pe_drive_init(&r,&c,2,0,1)==PE_INVALID && !r.initialized);
        CHECK(r.drive.latched==PE_F_CONFIG && r.pwm.inhibited && !r.drive.param.valid);
        c.bridge[j].duty=(PeRange){0.1001f,0.10011f};
        CHECK(pe_drive_init(&r,&c,2,0,1)==PE_OK && r.pwm.top==10000);
        CHECK(r.pwm.bounds.low[j]==1001 && r.pwm.bounds.high[j]==1001);
        CHECK(pe_target_init(&t,&c)==PE_INVALID && !t.rte.initialized && !t.tbprd);
        CHECK(t.rte.drive.latched==PE_F_CONFIG && t.rte.pwm.inhibited && !t.rte.drive.param.valid);
        CHECK(r.pwm.bounds.low[j]==1001 && r.pwm.bounds.high[j]==1001);
    }
    c=ProductConfig_Default();
    c.bridge[0].duty=(PeRange){0.2f,0.8f};
    CHECK(pe_drive_init(&r,&c,2,0,1)==PE_OK);
    c.bridge[0].duty=c.bridge[1].duty;
    c.bridge[1].duty=(PeRange){0.2f,0.8f};
    CHECK(pe_target_init(&t,&c)==PE_OK);
    CHECK(t.rte.pwm.bounds.low[0]==750 && t.rte.pwm.bounds.low[1]==1500);
    CHECK(r.pwm.bounds.low[0]==2000 && r.pwm.bounds.low[1]==1000);
    PePhases d={{0.5f,0.5f,0.5f,0.5f,0.5f,0.5f}};
    pe_pwm_compare_prepared(&d,&t.rte.pwm);
    pe_pwm_compare_prepared(&d,&r.pwm);
    CHECK(t.rte.pwm.compare[0]==3750 && r.pwm.compare[0]==5000);
    d.x[0]=0.2f;
    pe_pwm_compare_prepared(&d,&r.pwm);
    d.x[0]=0.125f;
    pe_pwm_compare_prepared(&d,&t.rte.pwm);
    CHECK(t.rte.pwm.compare[0]==938 && r.pwm.compare[0]==2000);
    d.x[0]=0.5f;
    d.x[5]=0.2f;
    pe_pwm_compare_prepared(&d,&t.rte.pwm);
    d.x[5]=0.125f;
    CHECK(t.rte.pwm.compare[5]==1500);
    pe_pwm_compare_prepared(&d,&r.pwm);
    c.period_us=200;
    CHECK(pe_target_init(&t,&c)==PE_OK && t.tbprd==15000);
    CHECK(t.rte.pwm.bounds.low[1]==3000 && r.pwm.bounds.low[1]==1000);
    CHECK(r.pwm.compare[5]==1250 && r.pwm.top==10000);
    /* 板级只允许内部计数。通用实例的完整区间不受影响。 */
    c=ProductConfig_Default();
    c.bridge[0].duty=c.bridge[1].duty=(PeRange){0,1};
    CHECK(pe_target_init(&t,&c)==PE_OK && pe_drive_init(&r,&c,2,0,1)==PE_OK);
    PeActuation a={.valid=true,.permit=true,.gate=PE_GATE_PWM,.duty={{-1,0,0.5f,0.5f,1,2}}};
    CHECK(pe_pwm_compare(&a,c.bridge,r.pwm.top,r.pwm.compare));
    CHECK(r.pwm.compare[0]==0 && r.pwm.compare[5]==10000);
    d=(PePhases){{0,0,0.5f,0.5f,1,1}};
    pe_pwm_compare_prepared(&d,&t.rte.pwm);
    pe_pwm_compare_prepared(&d,&r.pwm);
    const uint16_t board[6]={1,1,3750,3750,7499,7499};
    const uint16_t full[6]={0,0,5000,5000,10000,10000};
    CHECK(!memcmp(board,t.rte.pwm.compare,sizeof board));
    CHECK(!memcmp(full,r.pwm.compare,sizeof full));
    for (int j=0; j<2; ++j) {
        c.bridge[j].duty=j ? (PeRange){0.99995f,1} : (PeRange){0,0.00005f};
        CHECK(pe_target_init(&t,&c)==PE_INVALID && !t.tbprd && !t.rte.initialized);
        CHECK(t.rte.drive.latched==PE_F_CONFIG && t.rte.pwm.inhibited && !t.rte.drive.param.valid);
        c.bridge[j].duty=(PeRange){0,1};
    }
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
    CHECK(t.rte.drive.first_event == 50 && !t.rte.calls && t.rte.pwm.inhibited);
    /* 同样的完整禁用帧，到达期限当拍先判超时。 */
    for (uint32_t now = 4999; now <= 5001; ++now) {
        CHECK(pe_target_init(&t, &c) == PE_OK);
        PeDriveInput first = pe_pc_frame(&t.rte, 0, now,test_bus,3);
        const bool early = now < 5000;
        CHECK(pe_target_pwm_step(&t, now, &first) == (early ? PE_OK : PE_REJECTED));
        CHECK(t.rte.calls == (early ? 1U : 0U) && t.rte.pwm.inhibited);
        CHECK(t.output.faults == (early ? 0U : PE_F_FRAME));
    }
    CHECK(pe_target_init(&t, &c) == PE_OK);
    PeDriveInput in = {.instance = 1, .version = 1, .service_released = true, .trip_mask = 2};
    CHECK(pe_target_pwm_step(&t, 0, &in) == PE_REJECTED);
    CHECK(t.output.faults == PE_F_TRIP && !t.rte.calls && !t.busy);
    CHECK(pe_target_init(&t, &c) == PE_OK);
    in = pe_pc_frame(&t.rte, 0, 0,test_bus,3);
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
        PeDriveInput in = pe_pc_frame(&t.rte, k, k*100,test_bus,3);
        in.command.enable = k >= 3;
        CHECK(pe_target_pwm_step(&t, k*100, &in) == PE_OK);
        CHECK(t.entries == k+1 && t.completed == k+1 && t.rte.calls == k+1 && !t.busy);
        CHECK(t.rte.pwm.inhibited==(k<4) && !t.output.faults);
        CHECK(t.output.request.permit==(k==4));
    }
    CHECK(t.output.mode==PE_RUN && !t.rte.drive.first_cause);
    const uint16_t expected[6]={3750,4021,3479,3984,3984,3516};
    CHECK(!memcmp(t.rte.pwm.compare,expected,sizeof expected));
    /* 外部样本号独立于事件号。新事件重放或跳号时，整拍和分段入口均须锁存。 */
    for (uint32_t sample = 4; sample <= 6; sample += 2) {
        PeTarget run = t;
        PeDriveInput in = pe_pc_frame(&run.rte, 5, 500,test_bus,3);
        in.command.enable = true;
        in.sample = sample;
        CHECK(pe_target_pwm_step(&run, 500, &in) == PE_OK);
        CHECK(run.output.faults == PE_F_FRAME && run.output.mode == PE_FAILURE);
        CHECK(run.rte.pwm.inhibited && !run.output.request.valid && !run.rte.drive.control.current.integral.x[1]);
        PeDriveRte split = t.rte;
        PeDriveInput prepared;
        PeDriveOutput out;
        const PeWindowState w = pe_pc_window(&in);
        CHECK(pe_rte_begin(&split, &in, &w, &out, &prepared) == PE_OK);
        CHECK(split.drive.latched == PE_F_FRAME && split.pwm.inhibited);
    }
    /* 通过外部首帧建立回绕前的历史。电流帧龄达到一个周期时才过期。 */
    for (uint32_t age = 99; age <= 100; ++age) {
        CHECK(pe_target_init(&t, &c) == PE_OK);
        PeDriveInput in = pe_pc_frame(&t.rte, 0, 0,test_bus,3);
        in.sample = UINT32_MAX;
        CHECK(pe_target_pwm_step(&t, 0, &in) == PE_OK && !t.output.faults);
        in = pe_pc_frame(&t.rte, 1, 100,test_bus,3);
        in.sample = 0;
        in.time.sample_us[1] -= age;
        CHECK(pe_target_pwm_step(&t, 100, &in) == PE_OK);
        CHECK(t.output.faults == (age == 100 ? PE_F_FRAME : 0U));
    }
    /* 先交入带非零服务和命令字段的外部无效帧，再切到缺测原码。 */
    CHECK(pe_target_init(&t,&c)==PE_OK);
    PeDriveInput seed=pe_pc_frame(&t.rte,0,0,test_bus,3);
    seed.present=false;
    seed.adc.low=seed.adc.bus_failed=seed.adc.saturated=7;
    seed.command.reset=seed.command.direct_authorized=seed.reset_authorized=true;
    seed.command.direct.d=seed.command.direct.q=1;
    seed.bootstrap_id=seed.charging_mask=seed.exited_mask=7;
    seed.mechanical=1;
    CHECK(pe_target_pwm_step(&t,0,&seed)==PE_WAIT);
    PeF28335Raw raw={.inhibited=true,.irq_us=100,.position_status=PE_RDC_TIMEOUT};
    CHECK(pe_target_io_step(&t,&raw)==PE_REJECTED);
    CHECK(!t.input.position_valid && !t.input.mechanical && !t.input.present && !t.input.sample);
    CHECK(!t.input.adc.low && !t.input.adc.bus_failed && !t.input.adc.saturated);
    CHECK(!t.input.command.reset && !t.input.command.direct_authorized && !t.input.reset_authorized);
    CHECK(!t.input.command.direct.d && !t.input.command.direct.q && !t.input.command.target);
    CHECK(!t.input.bootstrap_id && !t.input.charging_mask && !t.input.exited_mask);
    CHECK(t.input.service_released && t.input.command.owner==1 && !t.input.command.enable);
    CHECK(pe_target_pwm_step(&t,200,NULL)==PE_REJECTED);
    CHECK(t.input.now_us==200 && !t.input.command.valid && !t.input.adc.reason);
    return 0;
}

int Test_Case_Step(const char *Case_Name)
{
    if (strcmp(Case_Name, "f28335_dispatch") != 0) return 2;
    CHECK(!clock_limits());
    CHECK(!pwm_periods());
    CHECK(!wait_and_trip());
    CHECK(!dispatch());
    return 0;
}
