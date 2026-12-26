/* SPDX-License-Identifier: Apache-2.0 */
#include "Sim_PWM_ISR.h"
#include "PC_PWM_ISR.h"
#include "Test_Common.h"
#include "F28335_ADC_Vectors.h"

typedef struct {
    double y[19];
    float diag[PE_ISR_DIAG];
    uint32_t event[PE_ISR_EVENT];
    uint8_t state[PE_ISR_STATE];
    uint16_t ok;
} Frame;

/* 参考向量由引脚电压独立量化。相电流为零，八路传感器具有不同的偏置。 */
static int raw_startup(void)
{
    const PeDriveConfig c = ProductConfig_Default();
    PeTarget board, host;
    CHECK(pe_target_init(&board,&c) == PE_OK && pe_target_init(&host,&c) == PE_OK);
    PeF28335Raw raw = {.inhibited=true, .adc_ready=true, .position_word=4025U<<4};
    memcpy(raw.adc, adc_vectors[ADC_ZERO_STARTUP], sizeof raw.adc);
    PeIsrOptions opt = {.board_timing=true, .raw_io=true, .dc={10,10}, .exit_trip_at=-1,
        .adc_miss_at=-1, .rdc_timeout_at=-1, .rdc_fault_at=-1, .bad_zero_at=-1};
    double u[11] = {0,0,0,0,0,0,0,0,0,63,0};
    Frame f;
    for (uint32_t k = 0; k < 2202; ++k) {
        raw.irq_us = (k+1)*100;
        CHECK(pe_target_io_step(&board,&raw)==PE_OK);
        pe_target_finish(&board,0);
        CHECK(pe_isr_host_step(&host,&opt,u,f.y,f.diag,f.event));
        for (int i=0; i<12; ++i) CHECK(f.event[PE_EVT_ADC0+i]==raw.adc[i]);
        CHECK(host.input.sample==k+1 && host.input.sample==board.input.sample);
        CHECK(host.output.mode==board.output.mode && !host.output.faults && !board.output.faults);
        CHECK(host.zero.count==board.zero.count && host.zero.ready==board.zero.ready);
        CHECK(host.zero.ready==(k>=2200) && f.event[PE_EVT_OFFSETS_USED]==(uint32_t)(k>=2201));
        CHECK(!memcmp(host.zero.offset,board.zero.offset,sizeof host.zero.offset));
        CHECK(!memcmp(&host.input.phase,&board.input.phase,sizeof host.input.phase));
        CHECK(host.rte.calls==board.rte.calls && host.rte.speed_due==board.rte.speed_due);
        CHECK(host.rte.pwm.inhibited && !f.y[6] && board.rte.pwm.inhibited && !board.output.request.valid);
    }
    CHECK(board.output.mode==PE_STANDBY && board.zero.count==1000);
    PeTarget damaged=board;
    PeF28335Raw bad=raw;
    bad.adc[1]=4095;
    bad.adc[6]=4095;
    CHECK(pe_target_io_step(&damaged,&bad)==PE_OK);
    CHECK(!(damaged.input.valid_mask&1) && damaged.input.phase.x[0]==0);
    CHECK(!(damaged.input.bus_mask&1) && !damaged.input.dc[0] && damaged.input.dc[1]>0);
    CHECK(damaged.input.adc.saturated&1);
    CHECK(damaged.input.adc.bus_saturated&1);
    CHECK(damaged.rte.pwm.inhibited && !damaged.output.request.valid);
    /* 校零以后，只有测试路径接收给定，固件入口继续保持禁用。 */
    for (int i=0; i<3; ++i) {
        raw.irq_us += 100;
        CHECK(pe_target_io_step(&board,&raw)==PE_OK && !board.input.command.enable);
        pe_target_finish(&board,0);
        u[7]=1.2;
        u[8]=1;
        CHECK(pe_isr_host_step(&host,&opt,u,f.y,f.diag,f.event));
        CHECK(f.y[6]==(i!=0) && board.rte.pwm.inhibited && !board.output.request.valid);
    }
    /* 后两拍经过编码器机械零点，两侧有效码的最短差为正两码。 */
    u[6]=-0.0015;
    CHECK(pe_isr_host_step(&host,&opt,u,f.y,f.diag,f.event) && host.rdc.last_good==4024);
    u[6]=0.0015;
    CHECK(pe_isr_host_step(&host,&opt,u,f.y,f.diag,f.event) && host.rdc.delta==2);
    CHECK(host.input.position_valid && !host.rdc.fault);
    return 0;
}

/* 交错推进两个实例。带观测的模型入口和不采集诊断的连续 C 服务逐拍比较。 */
int main(int argc, char **argv)
{
    if (argc==2 && !strcmp(argv[1],"raw")) return raw_startup();
    uint8_t history[2][PE_ISR_STATE] = {{0}};
    PeTarget ref[2];
    for (int i = 0; i < 2; ++i) {
        PeDriveConfig config = ProductConfig_Default();
        config.motor = i ? MTR_DTPPMSM_02 : MTR_DTPPMSM_01;
        CHECK(pe_target_init(&ref[i], &config) == PE_OK);
    }
    for (uint32_t k = 0; k < 42; ++k) {
        for (int i = 0; i < 2; ++i) {
            const double input[11] = {0,0,0,0,0,0,0,i ? 12 : 0.3,k>=3,63,0};
            const double options[14] = {i,i,i ? -1 : 32};
            const PeIsrOptions opt = {.speed_mode=i!=0,.board_timing=i!=0,
                .exit_trip_at=options[2]};
            Frame a, b;
            double y[19];
            pe_sim_pwm_isr(input,i+1,options,history[i],a.y,a.diag,a.event,a.state,&a.ok);
            pe_sim_pwm_isr(input,i+1,options,history[i],b.y,b.diag,b.event,b.state,&b.ok);
            CHECK(a.ok && b.ok && !memcmp(a.y,b.y,sizeof a.y));
            CHECK(!memcmp(a.diag,b.diag,sizeof a.diag) && !memcmp(a.event,b.event,sizeof a.event));
            CHECK(pe_isr_host_step(&ref[i],&opt,input,y,NULL,NULL) && !memcmp(y,a.y,sizeof y));
            CHECK(a.event[PE_EVT_EVENT] == k && a.event[PE_EVT_ASW_CALLS] == k+1);
            const uint32_t speed_due = (uint32_t)(k%10==9);
            CHECK(a.event[PE_EVT_SPEED_DUE] == speed_due);
            if (i && k >= 9) {
                CHECK(a.event[PE_EVT_SPEED_UPDATED] == speed_due);
                CHECK(a.event[PE_EVT_TORQUE_ORIGIN] == k-(k+1)%10);
                CHECK(a.diag[PE_DIAG_TORQUE_READ] == a.diag[PE_DIAG_TORQUE_HOLD]);
            }
            if (!i && k >= 32U) {
                CHECK(a.event[PE_EVT_FAULTS] == PE_F_TRIP && y[6] == 0);
                CHECK(a.event[PE_EVT_TRIP_EXIT] == (uint32_t)(k == 32U));
                CHECK(a.event[PE_EVT_REQUEST] == (uint32_t)(k == 32U));
            } else if (i && k >= 10U) {
                CHECK(!a.event[PE_EVT_FAULTS] && y[6] == 1);
            }
            for (size_t j=sizeof(PeTarget); j<PE_ISR_STATE; ++j) CHECK(!a.state[j]);
            memcpy(history[i],a.state,sizeof a.state);
        }
    }
    return 0;
}
