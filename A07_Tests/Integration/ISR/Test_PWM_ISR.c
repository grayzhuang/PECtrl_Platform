/* SPDX-License-Identifier: Apache-2.0 */
#include "Sim_PWM_ISR.h"
#if PE_INTEGRATION_TEST
#include "Drive_Ctrl_Internal.h"
#endif
#include "PC_PWM_ISR.h"
#include <float.h>
#include "Test_Intf.h"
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
    /* 沿用本次真实校零历史，分别考察低有效掩码和错误启动命令。 */
    for (int k=0;k<3;++k) {
        PeTarget trial=host;
        PeDriveCommand cmd={.source=k==0?PE_DIRECT:PE_TORQUE,.target=k==1?NAN:0,.enable=true};
        CHECK(pe_target_virtual_step(&trial,&raw,&cmd)==PE_OK);
        pe_target_finish(&trial,0);
        CHECK(trial.rte.drive.mode==PE_STANDBY && !trial.output.request.valid);
        CHECK(pe_target_adc_configure(&trial,&host.adc.active.config,1,0,true,true)==PE_REJECTED);
    }
    PeTarget partial=host;
    u[9]=62; u[13]=1;
    CHECK(pe_isr_host_step(&partial,&opt,u,f.y,f.diag,f.event));
    CHECK(f.event[PE_EVT_ADC_READY] && !f.event[PE_EVT_OFFSETS_USED]);
    CHECK(f.event[PE_EVT_ADC1]==4095 && f.event[PE_EVT_ADC9]==4095 && !f.y[6]);
    u[9]=63; u[13]=3;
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
#if PE_INTEGRATION_TEST
            CHECK(IT_current.event==dirty.input.event && IT_current.instance==dirty.input.instance);
            CHECK(IT_current.transformed==dirty.output.loop_called);
            if (IT_current.transformed) {
                PeAngles a;
                CHECK(IT_current.sampled && IT_current.same_sample && IT_current.same_center);
                CHECK(PhaseAngle_Calc(&dirty.rte.active,&dirty.input.time,dirty.output.motion,&a));
                CHECK(IT_current.sample==a.sample[0] && IT_current.center==a.center[0]);
            }
#endif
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
        CHECK(f.event[PE_EVT_REQUEST] && f.y[6] && f.event[PE_EVT_MOD_LIMITING]==(uint32_t)held);
        CHECK(f.event[PE_EVT_INTEGRATED]==(uint32_t)!held && f.diag[PE_DIAG_SCALE_UVW]==1);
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

/* 入口分别核对工程量帧、原码校正和 C Caller 的失败交付。 */
/* 使用同一主机入口和原码时序。只在冷启动时改变配置。 */
static int host_edges(void)
{
    const PeDriveConfig cfg=ProductConfig_Default();
    PeTarget t={0};
    Frame f;
    PeIsrOptions opt={.board_timing=true,.raw_io=true,.adc_miss_at=-1,.rdc_fault_at=-1,
        .rdc_timeout_at=-1,.bad_zero_at=-1,.exit_trip_at=-1};
    double u[14]={0,0,0,0,0,0,0,0,0,63,0,48,48,3};
    const double automatic[]={0,0,0,1};
    CHECK(!pe_isr_adc_start(NULL,automatic) && !pe_isr_adc_start(&t,automatic));
    CHECK(!pe_isr_host_step(&t,&opt,u,f.y,NULL,NULL));
    CHECK(pe_target_init(&t,&cfg)==PE_OK);
    PeDriveCommand command={0};
    PeF28335Raw raw={0};
    CHECK(pe_target_virtual_step(&t,NULL,&command)==PE_INVALID);
    CHECK(pe_target_virtual_step(&t,&raw,NULL)==PE_INVALID && !t.entries);
    CHECK(!pe_isr_adc_start(&t,NULL));
    CHECK(!pe_isr_adc_start(&t,(double[]){0,0,-1,1}));
    CHECK(!pe_isr_adc_start(&t,(double[]){0,0,0,1e40}));
    CHECK(pe_isr_adc_start(&t,(double[]){0,0,2,1}) && t.adc.active.version==2);
    CHECK(pe_isr_adc_start(&t,(double[]){0,0,0,1.01}) && t.adc.active.version==3);
    CHECK(pe_isr_adc_start(&t,automatic) && t.adc.active.version==4);
    CHECK(!pe_isr_host_step(NULL,&opt,u,f.y,NULL,NULL));
    CHECK(!pe_isr_host_step(&t,NULL,u,f.y,NULL,NULL));
    CHECK(!pe_isr_host_step(&t,&opt,NULL,f.y,NULL,NULL));
    CHECK(!pe_isr_host_step(&t,&opt,u,NULL,NULL,NULL));
    opt.board_timing=false;
    CHECK(!pe_isr_host_step(&t,&opt,u,f.y,NULL,NULL));
    opt.board_timing=true; u[10]=0.3;
    CHECK(!pe_isr_host_step(&t,&opt,u,f.y,NULL,NULL));
    u[10]=0; u[9]=64;
    CHECK(!pe_isr_host_step(&t,&opt,u,f.y,NULL,NULL));
    opt.raw_io=false;
    CHECK(!pe_isr_host_step(&t,&opt,u,f.y,NULL,NULL) && !t.entries);
    u[9]=63; opt.raw_io=true; opt.adc_miss_at=0;
    CHECK(pe_isr_host_step(&t,&opt,u,f.y,f.diag,f.event));
    CHECK(t.status==PE_WAIT && !f.event[PE_EVT_SPEED_DUE]);
    opt.adc_miss_at=-1;
    u[0]=NAN; u[1]=-100; u[2]=100; u[6]=NAN;
    CHECK(pe_isr_host_step(&t,&opt,u,f.y,f.diag,f.event));
    CHECK(f.event[PE_EVT_ADC1]==4095 && !f.event[PE_EVT_ADC0] && f.event[PE_EVT_ADC4]==4095);
    CHECK(f.event[PE_EVT_RDC_STATUS]==PE_RDC_TIMEOUT && !f.event[PE_EVT_POSITION_VALID]);
    u[0]=u[1]=u[2]=u[6]=0;
    f.diag[0]=123;
    CHECK(pe_isr_host_step(&t,&opt,u,f.y,f.diag,NULL) && f.diag[0]==123);

    for (int k=0;k<5;++k) {
        PeDriveConfig c=cfg;
        if (k==0) c.prediction_us=80;
        if (k==1) c.prediction_us=120;
        if (k==2) c.prediction_us=UINT32_MAX;
        if (k==3) c.speed_kp=FLT_MAX;
        if (k==4) c.kp.x[PE_MQ]=FLT_MAX;
        CHECK(pe_target_init(&t,&c)==PE_OK);
        opt.speed_mode=k==3;
        for (int j=0;j<2210;++j) {
            u[6]=k==2 && j>=2202 ? 0.001534 : 0;
            u[7]=k==3 ? 20 : 1.2;
            u[8]=j>=2202;
            CHECK(pe_isr_host_step(&t,&opt,u,f.y,f.diag,f.event));
            if (k==0 || (k<=2 && j==2202) || t.output.faults) break;
        }
        CHECK(!t.output.request.valid && t.rte.pwm.inhibited);
        if (!k) CHECK(t.status==PE_REJECTED && !t.rte.acquired);
        if (k==1 || k==2) CHECK(t.output.mode==PE_RUN && !t.output.faults && !t.rte.drive.control.current.previous);
        if (k==3) CHECK(t.output.faults==PE_F_COMMAND && f.event[PE_EVT_SPEED_CALLED] &&
                        !f.event[PE_EVT_SPEED_VALID] && !f.event[PE_EVT_LOOP_CALLED]);
        if (k==4) CHECK(t.output.faults==PE_F_CONTROL && f.event[PE_EVT_LOOP_CALLED] &&
                        !f.event[PE_EVT_INTEGRATED] && !f.event[PE_EVT_REQUEST]);
    }
    return 0;
}
static int host_inputs(void)
{
    const PeDriveConfig c=ProductConfig_Default();
    double u[14]={0,0,0,0,0,0,0,0,0,63,0,48,30,3};
    const uint8_t initial[PE_ISR_STATE]={0};
    Frame f;
    PeTarget t;
    CHECK(pe_target_init(&t,&c)==PE_OK);
    const double invalid[][4]={{2,0,0,1},{0,-1,0,1},{1,0,4095,1},{0,1,0,0},{0,1,0,NAN}};
    for (unsigned j=0;j<sizeof invalid/sizeof invalid[0];++j)
        CHECK(!pe_isr_adc_start(&t,invalid[j]) && t.adc.active.version==1 && !t.entries);
    for (int mode=0;mode<4;++mode) {
        const double options[12]={0,1,-1,1,-1,-1,-1,-1,mode&1,mode>>1,mode?4:0,mode?0.999:1};
        pe_sim_pwm_isr(u,1,options,initial,f.y,f.diag,f.event,f.state,&f.ok);
        CHECK(f.ok && f.event[PE_EVT_ADC_MANUAL]==(unsigned)mode);
        CHECK(f.event[PE_EVT_ADC_VERSION]==(mode?2U:1U) && f.event[PE_EVT_ADC_READY]);
        CHECK(f.diag[PE_DIAG_ADC_ZERO_CODE]==(mode&1 ? 4 : 5));
        if (mode&2) CHECK(NEAR(f.diag[PE_DIAG_ADC_GAIN],0.999));
        memcpy(&t,f.state,sizeof t);
        CHECK(t.entries==1 && !pe_isr_adc_start(&t,options+8));
    }
    const double bad[12]={0,1,-1,1,-1,-1,-1,-1,1,1,4,0};
    pe_sim_pwm_isr(u,1,bad,initial,f.y,f.diag,f.event,f.state,&f.ok);
    CHECK(!f.ok);
    for (int i=0;i<19;++i) CHECK(f.y[i]==0);
    for (int i=0;i<PE_ISR_DIAG;++i) CHECK(f.diag[i]==0);
    for (int i=0;i<PE_ISR_EVENT;++i) CHECK(!f.event[i]);
    CHECK(pe_replay_status_ok(PE_WAIT) && pe_replay_status_ok(PE_REJECTED));
    CHECK(pe_replay_status_ok(PE_OK) && !pe_replay_status_ok(PE_INVALID));
    PeDriveRte r;
    CHECK(pe_drive_init(&r,&c,1,0,1)==PE_OK);
    const double wrong[][2]={{8,2},{9,-1},{9,64},{9,0.5},{13,4},{13,-1},{13,1.5}};
    for (unsigned j=0;j<sizeof wrong/sizeof wrong[0];++j) {
        int col=(int)wrong[j][0];
        double saved=u[col];
        u[col]=wrong[j][1];
        CHECK(!pe_replay_step(&r,0,u,f.y) && !r.acquired);
        u[col]=saved;
    }
    for (uint32_t k=0;k<3;++k) CHECK(pe_replay_step(&r,k,u,f.y) && !f.y[6]);
    CHECK(f.y[16]==1 && f.y[17]==PE_STANDBY && NEAR(f.y[18],0.1));
    u[10]=0.3;
    CHECK(pe_replay_step(&r,3,u,f.y) && f.y[16]==2 && NEAR(f.y[18],0.3));
    u[8]=1;
    CHECK(!pe_replay_step(&r,4,u,f.y) && r.active.version==2);
    CHECK(!host_edges());
    pe_sim_pwm_isr(u,3,bad,initial,f.y,f.diag,f.event,f.state,&f.ok);
    CHECK(!f.ok && !f.y[6] && !f.event[PE_EVT_VERSION]);
    CHECK(pe_drive_init(&r,&c,1,0,1)==PE_OK);
    u[8]=0;
    CHECK(!pe_replay_step(&r,2147483647U,u,f.y) && !r.cal.id);
    CHECK(!pe_replay_step(&r,0,u,f.y) && r.cal.status==PE_IDLE && r.cal.id==1 && r.active.version==1);
    u[10]=-1;
    CHECK(!pe_replay_step(&r,1,u,f.y) && r.cal.status==PE_DENIED);
    u[10]=0;
    CHECK(pe_replay_step(&r,2,u,f.y) && !pe_replay_step(&r,2,u,f.y) && r.calls==1);
    return 0;
}

/* 交错推进两个实例。带观测的模型入口和不采集诊断的连续 C 服务逐拍比较。 */
int Test_Case_Step(const char *Case_Name)
{
    if (!strcmp(Case_Name, "raw")) return raw_startup();
    if (!strcmp(Case_Name, "host")) return host_inputs();
    if (strcmp(Case_Name, "pwm_isr") != 0) return 2;
    float last[2][4]={{0}};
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
            /* 零速、零反馈。此处给定保持在线性区，按本实例上一拍的提交值核对。 */
            if (a.event[PE_EVT_LOOP_CALLED]) {
                for (int axis=0;axis<4;++axis) {
                    const double set=a.diag[PE_DIAG_I_REF_MD+axis];
                    const double old=last[i][axis];
                    const double raw=old+(axis<2 ? 1 : 2)*set;
                    const double next=old+(axis<2 ? 0.1 : 0.2)*set;
                    CHECK(a.diag[PE_DIAG_I_FBK_MD+axis]==0 && a.diag[PE_DIAG_U_FF_MD+axis]==0);
                    CHECK(a.diag[PE_DIAG_INT_OLD_MD+axis]==old);
                    CHECK(NEAR(a.diag[PE_DIAG_U_RAW_MD+axis],raw) && NEAR(a.diag[PE_DIAG_U_CMD_MD+axis],raw));
                    CHECK(NEAR(a.diag[PE_DIAG_INT_CAND_MD+axis],next));
                    const bool trip=!i && k==32U;
                    const double final=trip ? 0 : a.event[PE_EVT_MOD_LIMITING] ? old : next;
                    CHECK(NEAR(a.diag[PE_DIAG_INT_STATE_MD+axis],final));
                    CHECK(a.y[11+axis]==a.diag[PE_DIAG_INT_STATE_MD+axis]);
                    last[i][axis]=a.diag[PE_DIAG_INT_STATE_MD+axis];
                }
            }
            if (i && k >= 9) {
                CHECK(a.event[PE_EVT_SPEED_UPDATED] == speed_due);
                CHECK(a.event[PE_EVT_TORQUE_ORIGIN] == k-(k+1)%10);
                CHECK(a.diag[PE_DIAG_TORQUE_READ] == a.diag[PE_DIAG_TORQUE_HOLD]);
            }
            if (!i && k >= 32U) {
                CHECK(a.event[PE_EVT_FAULTS] == PE_F_TRIP && y[6] == 0);
                CHECK(a.event[PE_EVT_TRIP_EXIT] == (uint32_t)(k == 32U));
                CHECK(a.event[PE_EVT_REQUEST] == (uint32_t)(k == 32U));
                CHECK(a.event[PE_EVT_INTEGRATED] == (uint32_t)(k == 32U));
                if (k==32U) CHECK(a.diag[PE_DIAG_INT_CAND_MQ]!=0);
                if (k==33U) CHECK(a.diag[PE_DIAG_INT_OLD_MQ]==0);
            } else if (i && k >= 10U) {
                CHECK(!a.event[PE_EVT_FAULTS] && y[6] == 1);
            }
            for (size_t j=sizeof(PeTarget); j<PE_ISR_STATE; ++j) CHECK(!a.state[j]);
            memcpy(history[i],a.state,sizeof a.state);
        }
    }
    return 0;
}
