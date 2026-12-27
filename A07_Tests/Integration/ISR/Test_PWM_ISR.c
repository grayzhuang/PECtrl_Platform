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
    PeIsrOptions opt = {.board_timing=true, .raw_io=true, .exit_trip_at=-1,
        .adc_miss_at=-1, .rdc_timeout_at=-1, .rdc_fault_at=-1, .bad_zero_at=-1};
    double u[PE_REPLAY_INPUTS] = {0,0,0,0,0,0,0,0,0,63,0,48,48,3};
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
    /* 从同一初态预填旧诊断，逐拍核对等待、调节、停机、再启动与故障。 */
    for (int speed=0; speed<2; ++speed) {
        PeTarget clean=host, dirty=host;
        PeIsrOptions test=opt;
        test.speed_mode=speed!=0;
        test.rdc_timeout_at=2234;
        double sequence[PE_REPLAY_INPUTS]={0,0,0,0,0,0,0,speed ? 12 : 1.2,0,63,0,48,48,3};
        for (int k=2202; k<=2235; ++k) {
            sequence[8]=k<2214 || k>=2217;
            dirty.output=(PeDriveOutput){
                .mode=PE_RUN,.faults=PE_F_TRIP,.speed_feedback=999,.limited=true,
                .speed_called=true,.loop_called=true,.waiting=true,.old={{1,2,3,4}},
                .request={.valid=true,.permit=true,.gate=PE_GATE_PWM,.load_id=99,.duty={{1,1,1,1,1,1}}},
                .command={.valid=true,.event=99,.point={.estimate=1}},.motion={1,2,3,true},
                .feedback={{1,2,3,4}},.control={.limited=15,.next={{1,2,3,4}}},
                .modulation={.limiting=3,.scale={1,1},.duty={{1,1,1,1,1,1}}}};
            clean.output=(PeDriveOutput){0};
            Frame reference;
            CHECK(pe_isr_host_step(&clean,&test,sequence,reference.y,reference.diag,reference.event));
            CHECK(pe_isr_host_step(&dirty,&test,sequence,f.y,f.diag,f.event));
            CHECK(!memcmp(reference.y,f.y,sizeof f.y) && !memcmp(reference.diag,f.diag,sizeof f.diag));
            CHECK(!memcmp(reference.event,f.event,sizeof f.event));
            CHECK(dirty.output.command.event==clean.output.command.event);
            CHECK(dirty.output.request.load_id==clean.output.request.load_id);
            CHECK(!memcmp(&dirty.output.request.duty,&clean.output.request.duty,sizeof(PePhases)));
            if (k>=2214 && k<2217) CHECK(dirty.output.mode==PE_STANDBY && !dirty.output.request.permit);
            if (k==2233) CHECK(dirty.output.request.permit && dirty.output.loop_called);
            if (k==2234) CHECK(dirty.output.faults==PE_F_MOTION && !dirty.output.request.permit);
        }
    }
    PeTarget damaged=board;
    PeF28335Raw bad=raw;
    bad.adc[1]=4095;
    bad.adc[6]=4095;
    CHECK(pe_target_io_step(&damaged,&bad)==PE_OK);
    CHECK(!(damaged.input.valid_mask&1) && damaged.input.phase.x[0]==0);
    CHECK(!(damaged.input.bus_mask&1) && !damaged.input.Dc_Bus_Volt_Meas[0] && damaged.input.Dc_Bus_Volt_Meas[1]>0);
    CHECK(damaged.input.adc.saturated&1);
    CHECK(damaged.input.adc.bus_saturated&1);
    CHECK(damaged.rte.pwm.inhibited && !damaged.output.request.valid);
    /* 只改变原码入口电压及质量。无效通道不得沿用上次读数或掩盖另一桥欠压。 */
    PeTarget missing=host;
    u[11]=30; u[12]=10; u[13]=2;
    CHECK(pe_isr_host_step(&missing,&opt,u,f.y,f.diag,f.event));
    CHECK(f.event[PE_EVT_BUS_VALID]==2 && f.event[PE_EVT_BUS_LATCHED]==PE_BUS_UVW_UNDER);
    CHECK((f.event[PE_EVT_FAULTS]&(PE_F_BUS|PE_F_UNDER))==(PE_F_BUS|PE_F_UNDER));
    CHECK(f.diag[PE_DIAG_ADC_V_DC1]==0 && f.event[PE_EVT_ADC9]==142 && !f.y[6]);
    /* 从校零完成的同一初态开始。先建积分，再让 ABC 连续两拍跨度饱和。 */
    PeTarget limited=host;
    double stimulus[PE_REPLAY_INPUTS]={0,0,0,0,0,0,0,1.2,1,63,0,30,48,3};
    double old[4]={0};
    for (int k=2202;k<=2206;++k) {
        const bool held=k==2204 || k==2205;
        stimulus[0]=held ? -11.5 : 0;
        stimulus[1]=stimulus[2]=held ? 5.75 : 0;
        CHECK(pe_isr_host_step(&limited,&opt,stimulus,f.y,f.diag,f.event));
        CHECK(f.event[PE_EVT_EVENT]==(uint32_t)k && !f.event[PE_EVT_FAULTS]);
        if (k==2202) continue;
        CHECK(f.event[PE_EVT_REQUEST] && f.y[6] && f.event[PE_EVT_MOD_LIMITING]==held);
        CHECK(f.event[PE_EVT_INTEGRATED]==!held && f.diag[PE_DIAG_SCALE_UVW]==1);
        CHECK((f.diag[PE_DIAG_SCALE_ABC]<1)==held);
        if (k==2203) memcpy(old,f.y+11,sizeof old);
        if (held) CHECK(!memcmp(old,f.y+11,sizeof old));
    }
    CHECK(NEAR(old[1],0.2) && NEAR(f.y[12],0.4));
    u[11]=u[12]=48; u[13]=3;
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
            const double input[PE_REPLAY_INPUTS] = {0,0,0,0,0,0,0,i ? 12 : 0.3,k>=3,63,0,
                                                    (k+i)%2 ? 30 : 48,(k+i)%2 ? 48 : 30,3};
            const double options[12] = {i,i,i ? -1 : 32};
            const PeIsrOptions opt = {.speed_mode=i!=0,.board_timing=i!=0,
                .exit_trip_at=options[2]};
            Frame a, b;
            double y[19];
            pe_sim_pwm_isr(input,i+1,options,history[i],a.y,a.diag,a.event,a.state,&a.ok);
            pe_sim_pwm_isr(input,i+1,options,history[i],b.y,b.diag,b.event,b.state,&b.ok);
            CHECK(a.ok && b.ok && !memcmp(a.y,b.y,sizeof a.y));
            CHECK(!memcmp(a.diag,b.diag,sizeof a.diag) && !memcmp(a.event,b.event,sizeof a.event));
            CHECK(pe_isr_host_step(&ref[i],&opt,input,y,NULL,NULL) && !memcmp(y,a.y,sizeof y));
            CHECK(a.diag[PE_DIAG_ADC_V_DC1]==input[11] && a.diag[PE_DIAG_ADC_V_DC2]==input[12]);
            CHECK(a.event[PE_EVT_BUS_VALID]==3 && !a.event[PE_EVT_BUS_LATCHED]);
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
