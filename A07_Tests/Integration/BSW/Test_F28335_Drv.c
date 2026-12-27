/* SPDX-License-Identifier: Apache-2.0 */
#include "DSP28x_Project.h"
#include "F28335_Target.h"
#include "Drive_PC.h"
#include "Test_Common.h"
#include "F28335_ADC_Vectors.h"
#include <float.h>

static const float test_bus[2] = {48,48};

struct EPWM_REGS EPwm1Regs, EPwm2Regs, EPwm3Regs, EPwm4Regs, EPwm5Regs, EPwm6Regs;
static struct EPWM_REGS *const phases[] = {
    &EPwm1Regs, &EPwm2Regs, &EPwm3Regs, &EPwm4Regs, &EPwm5Regs, &EPwm6Regs
};
TestAdc AdcRegs;
TestSpi SpiaRegs;
TestGpio GpioDataRegs, GpioCtrlRegs;
TestClock SysCtrlRegs;
static TestTimer timer;
static bool freeze;
static uint16_t rx[2], replies, transfers;
/* 只在 overlap 中按读计时器的轮次注入外设事件。 */
static struct {
    PeF28335Raw *raw;
    uint16_t poll, first, last, overflow, ready;
    bool early, cleared;
} schedule;

TestTimer *test_timer(void)
{
    if (!freeze) --timer.TIM.all;
    if (schedule.raw && (SpiaRegs.SPITXBUF || transfers)) {
        if (SpiaRegs.SPITXBUF) {
            SpiaRegs.SPITXBUF = 0;
            ++transfers;
        }
        const uint16_t n = ++schedule.poll;
        if (n == 1) {
            schedule.early = schedule.raw->adc[0] == 2210 && schedule.raw->adc[11] == 2801;
            /* 成功早取后改变替身结果，揭露收尾重复读取。 */
            if (schedule.early) AdcRegs.ADCRESULT0 = 0;
        }
        if (AdcRegs.ADCTRL2.bit.RST_SEQ1 || AdcRegs.ADCST.bit.INT_SEQ1_CLR ||
            EPwm1Regs.ETCLR.bit.SOCA) schedule.cleared = true;
        if (n == schedule.ready) {
            AdcRegs.ADCST.bit.SEQ1_BSY = 0;
            AdcRegs.ADCST.bit.INT_SEQ1 = 1;
        }
        SpiaRegs.SPISTS.bit.OVERRUN_FLAG = n == schedule.overflow;
        SpiaRegs.SPISTS.bit.INT_FLAG = n == (transfers == 1 ? schedule.first : schedule.last);
        SpiaRegs.SPIRXBUF = transfers == 1 ? 0xffb9U : 0xfb00U;
        return &timer;
    }
    if (SpiaRegs.SPITXBUF) {
        SpiaRegs.SPITXBUF = 0;
        SpiaRegs.SPISTS.bit.INT_FLAG = transfers < replies;
        if (transfers < replies) SpiaRegs.SPIRXBUF = rx[transfers];
        ++transfers;
    }
    return &timer;
}

static void setup_sample(void)
{
    /* 真实驱动读取左对齐寄存器。测试原码与工程量判据分别维护。 */
    const uint16_t *codes = adc_vectors[ADC_PHASE_ORDER];
    AdcRegs.ADCRESULT0 = (uint16_t)(codes[0] << 4);
    AdcRegs.ADCRESULT1 = (uint16_t)(codes[1] << 4);
    AdcRegs.ADCRESULT2 = (uint16_t)(codes[2] << 4);
    AdcRegs.ADCRESULT3 = (uint16_t)(codes[3] << 4);
    AdcRegs.ADCRESULT4 = (uint16_t)(codes[4] << 4);
    AdcRegs.ADCRESULT5 = (uint16_t)(codes[5] << 4);
    AdcRegs.ADCRESULT6 = (uint16_t)(codes[6] << 4);
    AdcRegs.ADCRESULT7 = (uint16_t)(codes[7] << 4);
    AdcRegs.ADCRESULT8 = (uint16_t)(codes[8] << 4);
    AdcRegs.ADCRESULT9 = (uint16_t)(codes[9] << 4);
    AdcRegs.ADCRESULT10 = (uint16_t)(codes[10] << 4);
    AdcRegs.ADCRESULT11 = (uint16_t)(codes[11] << 4);
    AdcRegs.ADCST.bit.INT_SEQ1 = EPwm1Regs.ETFLG.bit.SOCA = 1;
    rx[0] = 4025;
    rx[1] = 0xb00; /* 位置字低四位故意非零，帧尾故障字为零。 */
    SpiaRegs.SPITXBUF = 0;
    SpiaRegs.SPISTS.bit.INT_FLAG = 0;
    transfers = 0;
    replies = 2;
}

static PeF28335Raw sample(void)
{
    setup_sample();
    PeF28335Raw raw = {0};
    pe_f28335_acquire(&raw);
    return raw;
}

static int overlap(void)
{
    CHECK(pe_f28335_init(7500));
    PeF28335Raw r = sample();
    CHECK(r.adc_ready && r.adc[0] == 2210 && r.adc[11] == 2801);
    /* 首字和次字均按同一起点，停表用例改按共同轮次。 */
    static const struct {
        uint16_t first, last, overflow, polls, sent;
        bool stopped;
        PeRdcStatus status;
    } cases[] = {
        {6, 12, 0, 12, 2, false, PE_RDC_OK},
        {6, 19, 0, 19, 2, false, PE_RDC_OK},
        {6, 20, 0, 20, 2, false, PE_RDC_TIMEOUT},
        {6, 21, 0, 20, 2, false, PE_RDC_TIMEOUT},
        {19, 24, 0, 20, 2, false, PE_RDC_TIMEOUT},
        {0, 0, 0, 20, 1, false, PE_RDC_TIMEOUT},
        {6, 12, 6, 6, 1, false, PE_RDC_OVERRUN},
        {6, 12, 12, 12, 2, false, PE_RDC_OVERRUN},
        {6, 512, 0, 512, 2, true, PE_RDC_OK},
        {6, 513, 0, 512, 2, true, PE_RDC_TIMEOUT}
    };
    for (unsigned i = 0; i < sizeof(cases)/sizeof(cases[0]); ++i) {
        for (int adc = 0; adc < 6; ++adc) {
            r.adc[0] = r.adc[11] = r.position_word = r.rdc_fault = 0xdeadU;
            AdcRegs.ADCRESULT0 = (2210U << 4) | 15U;
            AdcRegs.ADCST.bit.INT_SEQ1 = adc != 2 && adc != 5;
            AdcRegs.ADCST.bit.SEQ1_BSY = adc == 1 || adc == 3;
            EPwm1Regs.ETFLG.bit.SOCA = adc != 4;
            AdcRegs.ADCTRL2.bit.RST_SEQ1 = AdcRegs.ADCST.bit.INT_SEQ1_CLR = 0;
            EPwm1Regs.ETCLR.bit.SOCA = 0;
            GpioDataRegs.GPBSET.bit.GPIO57 = GpioDataRegs.GPBSET.bit.GPIO58 = 0;
            SpiaRegs.SPISTS = (union SPISTS_REG){0};
            SpiaRegs.SPICCR.bit.SPISWRESET = 0;
            transfers = 0;
            freeze = cases[i].stopped;
            timer.TIM.all = 9U; /* 首字后定时器跨零 */
            schedule.raw = &r;
            schedule.first = cases[i].first;
            schedule.last = cases[i].last;
            schedule.overflow = cases[i].overflow;
            schedule.ready = adc == 1 || adc == 2 ? 3 : 0;
            schedule.poll = 0;
            schedule.early = schedule.cleared = false;
            pe_f28335_acquire(&r);
            schedule.raw = NULL;
            CHECK(schedule.early == (adc == 0) && !schedule.cleared);
            CHECK(schedule.poll == cases[i].polls && transfers == cases[i].sent);
            CHECK(r.position_status == cases[i].status && !r.rdc_fault);
            CHECK(r.position_word == (cases[i].status == PE_RDC_OK ? 0xfb9bU : 0));
            CHECK(SpiaRegs.SPICCR.bit.SPISWRESET == (cases[i].status != PE_RDC_OK));
            CHECK(GpioDataRegs.GPBSET.bit.GPIO57 && GpioDataRegs.GPBSET.bit.GPIO58);
            CHECK(r.adc_ready == (adc < 3));
            CHECK(r.adc[0] == (adc < 3 ? 2210U : 0xdeadU));
            CHECK(AdcRegs.ADCTRL2.bit.RST_SEQ1 && AdcRegs.ADCST.bit.INT_SEQ1_CLR &&
                  EPwm1Regs.ETCLR.bit.SOCA);
        }
    }
    freeze = false;
    AdcRegs.ADCST.bit.INT_SEQ1 = 1;
    SpiaRegs.SPISTS.bit.BUFFULL_FLAG = 1;
    SpiaRegs.SPISTS.bit.INT_FLAG = 0;
    GpioDataRegs.GPBCLEAR.bit.GPIO57 = 0;
    pe_f28335_acquire(&r);
    CHECK(r.adc_ready && r.position_status == PE_RDC_STALE && !GpioDataRegs.GPBCLEAR.bit.GPIO57);
    SpiaRegs.SPISTS.bit.OVERRUN_FLAG = SpiaRegs.SPISTS.bit.INT_FLAG = 1;
    pe_f28335_acquire(&r);
    CHECK(r.position_status == PE_RDC_OVERRUN && !GpioDataRegs.GPBCLEAR.bit.GPIO57);
    SpiaRegs.SPISTS = (union SPISTS_REG){0};
    /* 两个目标交错推进，缺 ADC 和次字超时不能掩盖彼此。 */
    const PeDriveConfig c = ProductConfig_Default();
    PeTarget a, b;
    CHECK(pe_target_init(&a, &c) == PE_OK && pe_target_init(&b, &c) == PE_OK);
    r = sample();
    r.irq_us = 100;
    CHECK(pe_target_io_step(&a, &r) == PE_OK && pe_target_io_step(&b, &r) == PE_OK);
    r.irq_us = 200;
    r.position_status = PE_RDC_TIMEOUT;
    r.position_word = 0;
    r.adc_ready = false;
    CHECK(pe_target_io_step(&a, &r) == PE_OK);
    CHECK(a.adc_misses == 1 && a.adc.first.reason == PE_ADC_MISSING);
    CHECK(a.rdc.bad_event == 1 && a.rdc.bad_us == 200 && a.rdc.bad_reason == PE_RDC_LATE);
    CHECK(!a.rdc.history && !a.input.position_valid && a.rte.pwm.inhibited);
    CHECK((a.output.faults & (PE_F_MOTION | PE_F_FRAME)) == (PE_F_MOTION | PE_F_FRAME));
    r = sample();
    r.irq_us = 200;
    CHECK(pe_target_io_step(&b, &r) == PE_OK && !b.rdc.latched && !b.adc_misses);
    r.irq_us = 300;
    r.position_word = 100U << 4;
    CHECK(pe_target_io_step(&a, &r) == PE_OK && a.rdc.history && !a.rdc.delta);
    CHECK(!a.output.motion.ready && a.rdc.latched == PE_RDC_LATE && !a.rdc.fault);
    r.irq_us += 100;
    r.position_word += 16;
    CHECK(pe_target_io_step(&a, &r) == PE_OK && a.rdc.delta == 1 && a.rte.pwm.inhibited);
    return 0;
}

static int acquisition(void)
{
    const PeDriveConfig c = ProductConfig_Default();
    PeTarget t;
    CHECK(pe_target_init(&t, &c) == PE_OK && pe_f28335_init(t.tbprd));
    CHECK(AdcRegs.ADCTRL3.bit.SMODE_SEL && AdcRegs.ADCTRL1.bit.SEQ_CASC);
    CHECK(AdcRegs.ADCMAXCONV.all == 5 && AdcRegs.ADCCHSELSEQ1.all == 0x213 &&
          AdcRegs.ADCCHSELSEQ2.all == 0x74 && AdcRegs.ADCTRL2.bit.EPWM_SOCA_SEQ1);
    CHECK(EPwm1Regs.ETSEL.bit.SOCAEN && EPwm1Regs.ETSEL.bit.SOCASEL == ET_CTR_PRD);
    /* 替身读计数器时递减一次，检查驱动实际取得的首次中断时间。 */
    timer.TIM.all=UINT32_MAX-99U;
    PeF28335Raw r = sample();
    CHECK(r.adc_ready && r.inhibited && AdcRegs.ADCST.bit.INT_SEQ1_CLR && EPwm1Regs.ETCLR.bit.SOCA);
    CHECK(r.irq_us==100);
    CHECK(pe_target_io_step(&t, &r) == PE_OK && !t.output.faults && t.input.sample == 1);
    CHECK(t.input.valid_mask == 63 && t.input.bus_mask == 3 && t.dc_current_valid == 3);
    const double scale = 3.0/4095.0 * (2796.0*3.0/4095.0/2.048);
    for (int i = 0; i < 6; ++i)
        CHECK(NEAR(t.input.phase.x[i], ((2195 + i*10)*scale - 1.65)*24.99));
    CHECK(NEAR(t.input.Dc_Bus_Volt_Meas[0], 656*scale*99.920457) && NEAR(t.input.Dc_Bus_Volt_Meas[1], 669*scale*99.920457));
    CHECK(NEAR(t.dc_current[0], (2255*scale-1.65)*24.99));
    CHECK(NEAR(t.dc_current[1], (2265*scale-1.65)*24.99));
    CHECK(t.input.time.sample_us[0] == 50 && t.input.time.position_us == 100 &&
          t.input.time.load_us == 200 && t.input.time.center_us[1] == 250);
    r.irq_us = 201;
    CHECK(pe_target_io_step(&t, &r) == PE_OK && t.input.now_us == 200 && !t.output.faults);
    r.irq_us = 300;
    CHECK(pe_target_io_step(&t, &r) == PE_OK && t.output.mode == PE_INIT && !t.input.offsets_ok);
    CHECK(t.rte.calls == 3 && !t.input.command.enable && !t.output.request.valid);
    AdcRegs.ADCST.bit.SEQ1_BSY = 1;
    r = sample();
    r.irq_us = 400;
    CHECK(!r.adc_ready && pe_target_io_step(&t, &r) == PE_OK);
    CHECK(t.adc_misses == 1 && t.samples == 3 && !t.input.valid_mask && (t.output.faults & PE_F_FRAME));
    CHECK(pe_target_init(&t, &c) == PE_OK);
    AdcRegs.ADCST.bit.SEQ1_BSY = 0;
    r = sample();
    CHECK(r.adc_ready && r.adc[0] == 2210 && r.adc[10] == 5);
    r.irq_us = 100;
    r.adc[11] = r.adc[10];
    CHECK(pe_target_io_step(&t, &r) == PE_WAIT && !t.input.bus_mask && !t.input.valid_mask);
    r.adc[11] = 2801;
    r.adc[2] = 4095;
    r.irq_us += 100;
    CHECK(pe_target_io_step(&t, &r) == PE_WAIT && t.input.valid_mask == 55 && !t.rte.calls);
    EPwm5Regs.DBCTL.bit.POLSEL=DB_ACTV_HIC;
    r=sample();
    CHECK(!r.inhibited && EPwm5Regs.AQCSFRC.all==5);
    pe_f28335_inhibit();
    EPwm5Regs.AQCSFRC.all = 0;
    r = sample();
    r.irq_us = 300;
    CHECK(!r.inhibited && pe_target_io_step(&t, &r) == PE_WAIT && !t.output.faults && !t.rte.calls);
    pe_f28335_inhibit();
    CHECK(EPwm5Regs.AQCSFRC.all == 5);
    return 0;
}

static int resolver(void)
{
    PeTarget t;
    const PeDriveConfig c = ProductConfig_Default();
    CHECK(pe_target_init(&t, &c) == PE_OK && pe_f28335_init(t.tbprd));
    CHECK(GpioCtrlRegs.GPBDIR.bit.GPIO48 && GpioCtrlRegs.GPBDIR.bit.GPIO49 &&
          GpioCtrlRegs.GPBDIR.bit.GPIO58 && SpiaRegs.SPICCR.bit.SPICHAR == 11 && SpiaRegs.SPIBRR == 17);
    CHECK(GpioCtrlRegs.GPBDIR.bit.GPIO57 && !GpioCtrlRegs.GPBMUX2.bit.GPIO57 &&
          GpioDataRegs.GPBSET.bit.GPIO59 && GpioDataRegs.GPBCLEAR.bit.GPIO60);
    PeF28335Raw r = sample();
    CHECK(r.position_status == PE_RDC_OK && (r.position_word & 15U) == 11 && !r.rdc_fault);
    CHECK(transfers == 2 && GpioDataRegs.GPBCLEAR.bit.GPIO57 && GpioDataRegs.GPBSET.bit.GPIO57);
    r.irq_us = 100;
    CHECK(pe_target_io_step(&t, &r) == PE_OK && t.input.mechanical == 0);
    r.position_word = 4024U << 4;
    r.irq_us += 100;
    CHECK(pe_target_io_step(&t, &r) == PE_OK && NEAR(t.input.mechanical, PE_TAU_F*4095/4096));
    CHECK(!t.output.faults);
    pe_f28335_acquire(&r);
    CHECK(r.position_status == PE_RDC_STALE);
    replies = 1;
    transfers = 0;
    SpiaRegs.SPISTS.bit.INT_FLAG = 0;
    GpioDataRegs.GPBSET.bit.GPIO58 = 0;
    GpioDataRegs.GPBSET.bit.GPIO57 = 0;
    pe_f28335_acquire(&r);
    CHECK(r.position_status == PE_RDC_TIMEOUT && GpioDataRegs.GPBSET.bit.GPIO58 &&
          GpioDataRegs.GPBSET.bit.GPIO57 && transfers == 2 && !r.position_word && !r.rdc_fault);
    r.irq_us = 300;
    CHECK(pe_target_io_step(&t, &r) == PE_OK && (t.output.faults & PE_F_MOTION));
    CHECK(!t.input.position_valid && t.spi_errors == 1 && t.rdc.latched == PE_RDC_LATE);
    freeze = true;
    pe_f28335_acquire(&r);
    CHECK(r.position_status == PE_RDC_TIMEOUT);
    SpiaRegs.SPISTS.bit.OVERRUN_FLAG = 1;
    pe_f28335_acquire(&r);
    CHECK(r.position_status == PE_RDC_OVERRUN);
    CHECK(pe_target_init(&t, &c) == PE_OK);
    CHECK(pe_target_io_step(&t, &r) == PE_REJECTED && !t.rte.calls && t.output.faults == PE_F_MOTION);
    return 0;
}

static int rdc_faults(void)
{
    PeTarget t;
    PeDriveConfig c = ProductConfig_Default();
    CHECK(pe_f28335_init(7500) && pe_target_init(&t, &c) == PE_OK);
    PeF28335Raw r = sample();
    r.irq_us = 100;
    r.position_word = 0xfff0U;
    CHECK(pe_target_io_step(&t, &r) == PE_OK && t.input.position_valid);
    r.position_word = 0;
    r.irq_us += 100;
    CHECK(pe_target_io_step(&t, &r) == PE_OK && t.rdc.delta == 1 && !t.output.faults);
    r.position_word = 66U << 4;
    r.irq_us += 100;
    CHECK(pe_target_io_step(&t, &r) == PE_OK && t.rdc.fault == PE_RDC_JUMP);
    CHECK(t.rdc.bad_delta == 66 && t.rdc.bad_event == 2 && t.rdc.bad_us == 300);
    CHECK(!t.input.position_valid && !t.rte.drive.motion.started && t.output.faults == PE_F_MOTION);
    r.irq_us += 100;
    CHECK(pe_target_io_step(&t, &r) == PE_OK && !t.rdc.fault && !t.rdc.consecutive);
    CHECK(t.rdc.latched == PE_RDC_JUMP && t.input.position_valid && !t.output.motion.ready);
    CHECK(t.output.mode == PE_FAILURE && t.rte.pwm.inhibited);

    CHECK(pe_target_init(&t, &c) == PE_OK);
    for (int i = 0; i < 8; ++i) {
        transfers = 0;
        SpiaRegs.SPISTS.bit.INT_FLAG = 0;
        rx[1] = (uint16_t)(0xa00U | (1U << i));
        pe_f28335_acquire(&r);
        r.irq_us = (uint32_t)(i + 1) * 100U;
        CHECK(r.position_status == PE_RDC_OK && r.position_word == 0xfb9a && r.rdc_fault == (1U << i));
        CHECK(pe_target_io_step(&t, &r) == PE_REJECTED && t.output.faults == PE_F_MOTION);
        CHECK(t.rdc.device_count[i] == 1 && t.rdc.fault == (1U << i) && !t.input.position_valid);
    }
    CHECK(!t.rte.calls && !t.spi_errors && t.rdc.consecutive == 8 && t.rdc.latched == 0xff);
    r.irq_us += 100;
    r.rdc_fault = PE_RDC_LOS | PE_RDC_LOT;
    CHECK(pe_target_io_step(&t, &r) == PE_REJECTED && t.rdc.bad_reason == 0x48);
    CHECK(t.rdc.device_count[6] == 2 && t.rdc.device_count[3] == 2);
    r.irq_us += 100;
    r.position_status = PE_RDC_STALE;
    CHECK(pe_target_io_step(&t, &r) == PE_REJECTED && t.rdc.fault == PE_RDC_OLD);
    CHECK(t.rdc.device_count[3] == 2 && t.spi_errors == 1);
    return 0;
}

static int begin_zero(PeTarget *t, PeF28335Raw *r)
{
    const PeDriveConfig c = ProductConfig_Default();
    CHECK(pe_target_init(t, &c) == PE_OK && pe_f28335_init(t->tbprd));
    *r = sample();
    r->irq_us = 0;
    for (unsigned i = 0; i <= 1200; ++i) {
        r->irq_us += 100;
        CHECK(pe_target_io_step(t, r) == PE_OK && !t->output.faults);
        pe_target_finish(t, 0);
        CHECK(t->output.mode == (i < 1200 ? PE_INIT : PE_CALIB));
        CHECK(!t->input.offsets_ok && !t->zero.count && t->rte.pwm.inhibited);
        CHECK(!t->rte.drive.phase[0].release_ok);
    }
    return 0;
}

static int zero(void)
{
    PeTarget t;
    PeF28335Raw r;
    CHECK(!begin_zero(&t, &r));
    PeTarget drift=t;
    PeF28335Raw falling=r;
    for (int k=0;k<2;++k) {
        falling.irq_us+=100;
        falling.adc[1]=(uint16_t)(2201-k);
        CHECK(pe_target_io_step(&drift,&falling)==PE_OK && !drift.output.faults);
        pe_target_finish(&drift,0);
    }
    CHECK(drift.zero.low[0]<drift.zero.high[0] && !drift.zero.ready);
    const double scale = 3.0/4095.0 * (2796.0*3.0/4095.0/2.048);
    for (int i = 0; i < 1000; ++i) {
        r.irq_us += 100;
        r.adc[1] = (uint16_t)(2200 + 2*(i % 2));
        CHECK(pe_target_io_step(&t, &r) == PE_OK && !t.output.faults && t.output.mode == PE_CALIB);
        CHECK(!t.zero.ready && !t.input.offsets_ok && !t.output.request.valid);
        CHECK(t.zero.pending == (i == 999));
        pe_target_finish(&t, 0);
    }
    CHECK(t.zero.ready && !t.zero.pending && t.zero.count == 1000);
    for (int i = 0; i < 8; ++i)
        CHECK(NEAR(t.zero.offset[i], (2195 + i*10 + (i == 0))*scale));
    r.irq_us += 100;
    r.adc[1] = 2201;
    CHECK(pe_target_io_step(&t, &r) == PE_OK && t.input.offsets_ok && t.output.mode == PE_STANDBY);
    for (int i = 0; i < 6; ++i) CHECK(fabsf(t.input.phase.x[i]) < 0.0001f);
    CHECK(fabsf(t.dc_current[0]) < 0.0001f && fabsf(t.dc_current[1]) < 0.0001f);
    r.irq_us += 100;
    r.adc[1] += 100;
    r.adc[8] -= 100;
    CHECK(pe_target_io_step(&t, &r) == PE_OK && !t.output.faults);
    CHECK(fabs(t.input.phase.x[0] - 100*scale*24.99) < 0.0001 &&
          fabs(t.dc_current[1] + 100*scale*24.99) < 0.0001);
    CHECK(t.zero.count == 1000 && t.rte.pwm.inhibited && !t.output.request.valid);
    return 0;
}

static int zero_fail(void)
{
    PeTarget start, t;
    PeF28335Raw r;
    CHECK(!begin_zero(&start, &r));
    r.irq_us += 100;
    CHECK(pe_target_io_step(&start, &r) == PE_OK && start.zero.count == 1);
    pe_target_finish(&start, 0);
    for (int i = 0; i < 8; ++i) {
        t = start;
        PeF28335Raw bad = r;
        bad.irq_us += 100;
        switch (i) {
        case 0: bad.adc[8] = 4095; break; /* Idc2 */
        case 1: bad.adc[0] = 2450; break; /* Ib */
        case 2: bad.adc[7] += 20; break;  /* Idc1 */
        case 3: bad.position_word += 3U << 4; break;
        case 4: bad.adc_ready = false; break;
        case 5: bad.inhibited = false; break;
        case 6: bad.rdc_fault = PE_RDC_DOS_RANGE; break;
        case 7: bad.position_word -= 3U << 4; break;
        }
        CHECK(pe_target_io_step(&t, &bad) == PE_OK && t.output.mode == PE_FAILURE);
        pe_target_finish(&t, 0);
        CHECK((t.output.faults & PE_F_CONFIG) && !t.zero.ready && t.zero.count == 1);
        CHECK(!t.input.offsets_ok && !t.output.request.valid && t.rte.pwm.inhibited);
        if (i == 0) CHECK(t.zero.bad_channels == 128 && (t.zero.reason & PE_ZERO_INPUT));
        if (i == 1) CHECK(t.zero.bad_channels == 2 && (t.zero.reason & PE_ZERO_RANGE));
        if (i == 2) CHECK(t.zero.bad_channels == 64 && (t.zero.reason & PE_ZERO_SPREAD));
        if (i == 3 || i == 7) CHECK(t.zero.reason & PE_ZERO_MOVING);
        for (int j = 0; j < 8; ++j) CHECK(t.zero.offset[j] == 1.65f);
    }
    t = start;
    PeF28335Raw both = r;
    both.irq_us += 100;
    both.adc_ready = false;
    both.trip_phases = 32;
    CHECK(pe_target_io_step(&t,&both)==PE_OK);
    pe_target_finish(&t,0);
    CHECK((t.output.faults&(PE_F_TRIP|PE_F_CONFIG))==(PE_F_TRIP|PE_F_CONFIG));
    CHECK(t.output.mode==PE_FAILURE && !t.zero.ready && !t.output.request.permit && t.rte.pwm.inhibited);
    CHECK(t.rte.drive.first_cause==t.output.faults && t.rte.drive.first_event==t.input.event);
    CHECK(t.input.adc.reason==PE_ADC_MISSING && !t.input.sample && !t.input.adc.sample);
    CHECK(!t.input.adc.received && !t.input.adc.time_us && !t.input.valid_mask && !t.input.bus_mask);
    for (int i=0; i<6; ++i) CHECK(!t.input.identity[i] && !t.input.phase.x[i]);
    t = start;
    t.rte.drive.entered_us = r.irq_us + 100 - PE_STARTUP_LIMIT_US;
    r.irq_us += 100;
    CHECK(pe_target_io_step(&t, &r) == PE_OK && (t.output.faults & PE_F_TIMEOUT));
    CHECK((t.zero.reason & PE_ZERO_EXPIRED) && t.zero.count == 1);
    for (int i = 1; i < 1000; ++i) {
        if (i == 999) {
            const PeF28335Raw clean = r;
            t = start;
            r.inhibited = false;
            CHECK(pe_target_io_step(&t,&r)==PE_OK);
            pe_target_finish(&t,0);
            CHECK(!t.zero.ready && !t.zero.pending && (t.zero.reason & PE_ZERO_INTERRUPTED));
            r = clean;
        }
        CHECK(pe_target_io_step(&start, &r) == PE_OK);
        if (i != 999) pe_target_finish(&start, 0);
        r.irq_us += 100;
    }
    CHECK(start.zero.pending && start.zero.count == PE_ZERO_SAMPLES);
    /* 末拍已完成采样。逐相在出口引入新的真实跳闸。 */
    for (int i=0; i<6; ++i) {
        t=start;
        pe_target_finish(&t,(uint16_t)(1U<<i));
        CHECK(!t.zero.ready && !t.zero.pending && (t.zero.reason&PE_ZERO_INTERRUPTED));
        CHECK(t.output.faults==PE_F_TRIP && t.rte.pwm.inhibited);
        for (int j=0; j<8; ++j) CHECK(t.zero.offset[j]==1.65f);
    }
    t = start;
    pe_target_finish(&t, 0);
    CHECK(t.zero.ready && !t.zero.pending && !t.zero.reason);
    pe_target_finish(&start, 32);
    CHECK(!start.zero.ready && !start.zero.pending && start.output.mode == PE_FAILURE);
    CHECK(start.output.faults == PE_F_TRIP && (start.zero.reason & PE_ZERO_INTERRUPTED));
    for (int j = 0; j < 8; ++j) CHECK(start.zero.offset[j] == 1.65f);
    return 0;
}

static int pwm(void)
{
    PeTarget t;
    const PeDriveConfig c = ProductConfig_Default();
    /* 从旧复用及非复位方向初始化，确认未装过热通道不会残留为跳闸源。 */
    GpioCtrlRegs.GPAMUX1.bit.GPIO13 = 1;
    GpioCtrlRegs.GPAMUX2.bit.GPIO16 = 3;
    GpioCtrlRegs.GPADIR.bit.GPIO13 = GpioCtrlRegs.GPADIR.bit.GPIO16 = 1;
    for (int i = 0; i < 6; ++i) phases[i]->TZSEL.all = i < 3 ? 0x0300U : 0x1800U;
    CHECK(pe_target_init(&t, &c) == PE_OK && !pe_f28335_init(0) && pe_f28335_init(7500));
    CHECK(!GpioCtrlRegs.GPAMUX1.bit.GPIO13 && !GpioCtrlRegs.GPAMUX2.bit.GPIO16 &&
          !GpioCtrlRegs.GPADIR.bit.GPIO13 && !GpioCtrlRegs.GPADIR.bit.GPIO16);
    CHECK(GpioCtrlRegs.GPAMUX1.bit.GPIO12 == 1 && GpioCtrlRegs.GPAMUX1.bit.GPIO15 == 1 &&
          GpioCtrlRegs.GPAQSEL1.bit.GPIO12 == 3 && GpioCtrlRegs.GPAQSEL1.bit.GPIO15 == 3);
    for (int i = 0; i < 6; ++i) {
        const struct EPWM_REGS *p = phases[i];
        CHECK(p->TBPRD == 7500 && p->CMPA.half.CMPA == 3750 && p->DBRED == 300 && p->DBFED == 300);
        CHECK(p->TZSEL.all == (i < 3 ? 0x0100U : 0x0800U) && p->TZCTL.bit.TZA == TZ_FORCE_LO &&
              p->TZCTL.bit.TZB == TZ_FORCE_LO && p->AQCSFRC.all == 5);
        CHECK(p->ETSEL.bit.SOCAEN == (i == 0));
    }
    /* 不同的旧值和目标值能区分漏相、串相与部分写入。 */
    uint16_t compare[6] = {1000,2000,3000,4000,5000,6000};
    for (int n = 0; n < 10; ++n) {
        EPwm1Regs.TBSTS.bit.CTRDIR = n == 0;
        EPwm1Regs.ETFLG.bit.INT = n == 2;
        for (int i = 0; i < 6; ++i) {
            phases[i]->CMPCTL.bit.SHDWAFULL = n == 9 || n == i+3;
            phases[i]->CMPA.half.CMPA = (uint16_t)(11*(i+1));
        }
        pe_f28335_write(compare);
        CHECK(!pe_f28335_trips());
        for (int i = 0; i < 6; ++i) {
            CHECK(phases[i]->CMPA.half.CMPA == compare[i]);
            CHECK(phases[i]->DBCTL.bit.POLSEL == DB_ACTV_HIC && !phases[i]->AQCSFRC.all);
            CHECK(!phases[i]->AQSFRC.bit.RLDCSF);
            phases[i]->CMPCTL.bit.SHDWAFULL = 0;
        }
    }
    for (int j = 0; j < 6; ++j) {
        const uint16_t saved = compare[j];
        for (int n = 0; n < 2; ++n) {
            compare[j] = n ? 7499 : 1;
            pe_f28335_write(compare);
            CHECK(!pe_f28335_trips() && phases[j]->CMPA.half.CMPA == compare[j]);
            /* 使用合格的计数，实际周期降到或低于该值。 */
            const uint16_t period = phases[j]->TBPRD;
            phases[j]->TBPRD = n ? 7499 : 1;
            for (int i = 0; i < 6; ++i) phases[i]->CMPA.half.CMPA = (uint16_t)(11*(i+1));
            pe_f28335_write(compare);
            CHECK(!pe_f28335_trips());
            for (int i = 0; i < 6; ++i) {
                CHECK(phases[i]->CMPA.half.CMPA == 11*(i+1));
                CHECK(phases[i]->AQCSFRC.all == 5 && phases[i]->DBCTL.bit.POLSEL == DB_ACTV_HI);
                CHECK(phases[i]->AQSFRC.bit.RLDCSF == 3);
            }
            phases[j]->TBPRD = period;
        }
        compare[j] = saved;
    }
    for (uint32_t k = 0; k < 5; ++k) {
        PeDriveInput in = pe_pc_frame(&t.rte, k, 100*k,test_bus,3);
        in.command.enable = k >= 3;
        CHECK(pe_target_pwm_step(&t, 100*k, &in) == PE_OK && !t.output.faults);
    }
    CHECK(!t.rte.pwm.inhibited && t.output.request.valid);
    for (int i = 0; i < 6; ++i) {
        CHECK(phases[i]->CMPA.half.CMPA == 11*(i+1));
        phases[i]->AQCSFRC.all = 0;
    }
    GpioCtrlRegs.GPAMUX1.all = 1;
    pe_f28335_write(t.rte.pwm.compare);
    CHECK(!pe_f28335_trips() && !t.rte.pwm.inhibited);
    for (int i = 0; i < 6; ++i) {
        CHECK(phases[i]->CMPA.half.CMPA == 11*(i+1) && phases[i]->AQCSFRC.all == 5);
    }
    GpioCtrlRegs.GPAMUX1.all = 0;
    /* 与 ISR 相同的出口协议。外部调试器可在此调用内注入异步事件。 */
    GpioCtrlRegs.GPADIR.all |= 1;
    pe_f28335_write(t.rte.pwm.compare);
    GpioCtrlRegs.GPADIR.all &= ~1UL;
    EPwm3Regs.TZFLG.bit.OST=1;
    pe_f28335_write(t.rte.pwm.compare);
    for (int i=0;i<6;++i) CHECK(phases[i]->CMPA.half.CMPA==11*(i+1));
    EPwm3Regs.TZFLG.bit.OST=0;
    pe_f28335_write(t.rte.pwm.compare);
    const uint16_t trips = pe_f28335_trips();
    if (trips) pe_f28335_inhibit();
    pe_target_finish(&t, trips);
    CHECK(!trips && !t.output.faults && !t.rte.pwm.inhibited);
    for (int i = 0; i < 6; ++i) CHECK(phases[i]->CMPA.half.CMPA == t.rte.pwm.compare[i]);
    return 0;
}

static int trips(void)
{
    PeTarget t;
    const PeDriveConfig c = ProductConfig_Default();
    CHECK(pe_f28335_init(7500));
    for (int i = 0; i < 6; ++i) {
        CHECK(pe_target_init(&t, &c) == PE_OK);
        phases[i]->TZFLG.bit.OST = 1;
        PeF28335Raw r = sample();
        CHECK(r.trip_phases == (1U << i));
        CHECK(pe_target_io_step(&t, &r) == PE_REJECTED && t.output.faults == PE_F_TRIP);
        CHECK(t.input.trip_mask == (i < 3 ? 1 : 2) && !t.rte.calls && !t.output.request.valid);
        pe_f28335_inhibit();
        CHECK(pe_f28335_trips() == r.trip_phases);
        phases[i]->TZFLG.bit.OST = 0;
    }
    CHECK(pe_target_init(&t, &c) == PE_OK);
    phases[0]->TZFLG.bit.OST = phases[5]->TZFLG.bit.OST = 1;
    pe_f28335_inhibit();
    pe_target_finish(&t, pe_f28335_trips());
    CHECK(t.trip_phases == 33 && t.rte.drive.trip_bridge == 3 && t.output.faults == PE_F_TRIP);
    CHECK(t.rte.pwm.inhibited && pe_f28335_trips() == 33);
    phases[0]->TZFLG.bit.OST = phases[5]->TZFLG.bit.OST = 0;
    return 0;
}

/* 固定信号码 2064、实测地线 16。第三组专门区分乘单精度倒数与直接除法。 */
static int adc_sources(void)
{
    static const uint16_t refs[] = {2816,2800,2766};
    static const float expected[3][4] = {
        {1.4911648035049438f, 1.5086408853530884f, 1.4853626489639282f, 1.5027706623077393f},
        {1.4911648035049438f, 1.5000201463699341f, 1.4853626489639282f, 1.4941835403442383f},
        {1.4911648035049438f, 1.4817007780075073f, 1.4853626489639282f, 1.475935459136963f}
    };
    const PeDriveConfig c = ProductConfig_Default();
    for (int i = 0; i < 4; ++i) {
        PeTarget t;
        CHECK(pe_target_init(&t,&c)==PE_OK && pe_f28335_init(t.tbprd));
        const PeAdcConfig cal = {i<2 ? PE_ADC_MANUAL : PE_ADC_AUTO,
                                  i%2 ? PE_ADC_AUTO : PE_ADC_MANUAL,8,0.99f};
        CHECK(pe_target_adc_configure(&t,&cal,1,0,true,true)==PE_OK);
        PeF28335Raw raw = sample();
        raw.adc[1]=2064;
        raw.adc[10]=16;
        for (int n=0; n<3; ++n) {
            raw.irq_us=(uint32_t)(n+1)*100;
            raw.adc[11]=refs[n];
            CHECK(pe_target_io_step(&t,&raw)==PE_OK && !t.output.faults);
            CHECK(t.input.adc.version==2 && t.input.adc.sample==t.input.sample);
            CHECK(t.adc.frame.manual==(unsigned)((i<2 ? 1 : 0)+(i%2 ? 0 : 2)));
            CHECK(t.adc.frame.volts[0]==expected[n][i]);
            if (n==2 && i%2) CHECK(t.adc.frame.gain==0.9837167263031006f);
            CHECK(t.adc.frame.zero_code==(i<2 ? 8 : 16) && t.adc.frame.scale>0);
            CHECK(!memcmp(t.adc.frame.raw,raw.adc,sizeof raw.adc));
            pe_target_finish(&t, 0);
        }
        for (int n=0; n<2; ++n) {
            PeTarget bad=t;
            raw.irq_us=400;
            raw.adc[11]=n ? 4095 : 16;
            raw.adc[2]=4095;
            CHECK(pe_target_io_step(&bad,&raw)==PE_OK && bad.output.mode==PE_FAILURE);
            CHECK(bad.input.adc.reason==PE_ADC_REFERENCE && bad.input.adc.failed==255);
            CHECK(bad.input.adc.saturated==8 && !bad.input.valid_mask && !bad.input.bus_mask);
            CHECK(!bad.adc.frame.scale && bad.adc.frame.manual==t.adc.frame.manual);
            CHECK(!bad.input.adc.low && !bad.input.adc.high && bad.adc.first_data.raw[11]==raw.adc[11]);
            CHECK((bad.output.faults&(PE_F_SENSOR|PE_F_BUS))==(PE_F_SENSOR|PE_F_BUS));
        }
    }
    PeAdcSetup setup={0};
    PeAdcConfig a={PE_ADC_AUTO,PE_ADC_MANUAL,0,0.55f};
    CHECK(!pe_adc_prepare(NULL,1,&setup) && !pe_adc_prepare(&a,1,NULL));
    CHECK(!pe_adc_prepare(&a,0,&setup));
    PeTarget board;
    CHECK(pe_target_init(&board,&c)==PE_OK && pe_target_adc_configure(&board,&a,1,0,true,true)==PE_OK);
    PeF28335Raw sat=sample(); sat.adc[1]=4095;
    CHECK(pe_target_io_step(&board,&sat)==PE_WAIT && board.input.adc.saturated==1);
    CHECK(!board.input.adc.high && !(board.input.adc.recovery&1));
    a.gain=nextafterf(0,1);
    CHECK(!pe_adc_prepare(&a,2,&setup));
    a.gain=FLT_MAX;
    CHECK(!pe_adc_prepare(&a,2,&setup) && !setup.version);
    return 0;
}

/* 用真实的校零调度到达待机，不能靠写 ready 位获得控制资格。 */
static int standby_adc(PeTarget *t, PeF28335Raw *r)
{
    CHECK(!begin_zero(t,r));
    for (unsigned i=0; i<=PE_ZERO_SAMPLES; ++i) {
        r->irq_us+=100;
        CHECK(pe_target_io_step(t,r)==PE_OK && !t->output.faults);
        pe_target_finish(t, 0);
    }
    CHECK(t->rte.drive.mode==PE_STANDBY && t->zero.ready && t->input.offsets_ok);
    return 0;
}

static int adc_switch(void)
{
    PeTarget t;
    PeF28335Raw r;
    CHECK(!standby_adc(&t,&r));
    const PeAdcConfig request={PE_ADC_MANUAL,PE_ADC_MANUAL,5,1};
    PeTarget blank={0};
    CHECK(pe_target_adc_configure(NULL,&request,1,0,true,true)==PE_INVALID);
    CHECK(pe_target_adc_configure(&blank,&request,1,0,true,true)==PE_INVALID);
    CHECK(pe_target_adc_configure(&t,NULL,1,0,true,true)==PE_INVALID);
    PeTarget busy=t;
    PeCalibration edit={1,1,1,true,PE_EDIT,0.3f,{{2,2,2,2}},0};
    CHECK(pe_cal_request(&busy.rte,edit)==PE_QUEUED);
    CHECK(pe_target_adc_configure(&busy,&request,1,0,true,true)==PE_REJECTED);
    CHECK(pe_cal_idle(&busy.rte)==PE_IDLE);
    edit.action=PE_APPLY; ++edit.id;
    CHECK(pe_calibrate(&busy.rte,edit)==PE_READY);
    CHECK(pe_target_adc_configure(&busy,&request,1,0,true,true)==PE_REJECTED);
    CHECK(busy.rte.cal.status==PE_READY && busy.adc.active.version==1);
    const uint32_t now=r.irq_us+20000;
    for (int n=0;n<7;++n) {
        PeAdcConfig bad=request;
        if (n==0) bad.gain=0;
        if (n==1) bad.gain=NAN;
        if (n==2) bad.zero_code=INFINITY;
        if (n==3) bad.zero_code=-1;
        if (n==4) bad.zero_code=4095;
        if (n==5) bad.gain_source=(PeAdcSource)8;
        if (n==6) bad.zero_source=(PeAdcSource)8;
        CHECK(pe_target_adc_configure(&t,&bad,1,now,true,true)==PE_INVALID);
        CHECK(t.zero.ready && t.adc.active.version==1 && t.rte.acquired);
    }
    CHECK(pe_target_adc_configure(&t,&request,1,now,true,false)==PE_REJECTED);
    CHECK(t.adc.active.version==1 && t.zero.ready && t.rte.acquired);
    t.input.inhibited = false;
    CHECK(pe_target_adc_configure(&t,&request,1,now,true,true)==PE_REJECTED);
    t.input.inhibited = true;
    t.rte.pwm.inhibited = false;
    CHECK(pe_target_adc_configure(&t,&request,1,now,true,true)==PE_REJECTED);
    t.rte.pwm.inhibited = true;
    CHECK(pe_target_adc_configure(&t,&request,1,now,false,true)==PE_REJECTED);
    const uint32_t control_version=t.rte.active.version;
    CHECK(pe_target_adc_configure(&t,&request,2,now,true,true)==PE_REJECTED);
    PeTarget running=t;
    running.rte.drive.mode=PE_RUN;
    CHECK(pe_target_adc_configure(&running,&request,1,now,true,true)==PE_REJECTED);
    CHECK(running.zero.ready && running.adc.active.version==1);
    /* 停机后已有的历史记录只作重建输入，不参与控制或校零。 */
    t.rte.drive.first_cause=PE_F_TRIP;
    t.rte.drive.first_event=7;
    t.rte.drive.trip_bridge=1;
    t.adc.recorded=true;
    t.adc.first.event=9;
    t.adc.first_data.raw[3]=4095;
    t.rdc.failed=2;
    const uint32_t entries=t.entries, samples=t.samples;
    CHECK(pe_target_adc_configure(&t,&request,1,now,true,true)==PE_OK);
    CHECK(!t.rte.counter && !t.rte.speed_due && t.rte.start_us==now && t.rte.drive.adc_version==2);
    CHECK(t.rte.drive.first_cause==PE_F_TRIP && t.rte.drive.first_event==7 && !t.rte.drive.trip_bridge);
    CHECK(t.entries==entries && t.samples==samples && t.rdc.failed==2 && !t.rdc.history);
    CHECK(t.adc.recorded && t.adc.first.event==9 && t.adc.first_data.raw[3]==4095);
    CHECK(!t.zero.ready && !t.zero.count && !t.rte.acquired && !t.input.present);
    CHECK(t.rte.drive.mode==PE_SLEEP && t.rte.pwm.inhibited && t.adc.active.version==2);
    CHECK(t.rte.active.version==control_version && t.rte.drive.param.version==control_version);
    CHECK(!t.output.request.valid && t.rte.pwm.inhibited);
    for (int j=0;j<8;++j) CHECK(t.zero.offset[j]==1.65f);
    const uint32_t calls=t.rte.calls;
    r.irq_us=now;
    r.adc_ready=false;
    CHECK(pe_target_io_step(&t,&r)==PE_WAIT && t.rte.calls==calls && t.input.adc.reason==PE_ADC_MISSING);
    r.adc_ready=true;
    for (int k=0;k<2202;++k) {
        r.irq_us+=100;
        CHECK(pe_target_io_step(&t,&r)==PE_OK && !t.output.faults && t.input.adc.version==2);
        CHECK(!t.output.request.valid && t.input.offsets_ok==(k==2201));
        CHECK(t.zero.pending==(k==2200));
        pe_target_finish(&t, 0);
        CHECK(t.zero.ready==(k>=2200));
    }
    CHECK(t.output.mode==PE_STANDBY && t.zero.count==1000);

    /* 两种入口共用 RTE 时，未经过板级分派也可能已经离开 SLEEP。 */
    const PeDriveConfig cfg=ProductConfig_Default();
    PeTarget shared;
    CHECK(pe_target_init(&shared,&cfg)==PE_OK);
    PeDriveInput ext=pe_pc_frame(&shared.rte,0,0,test_bus,3);
    PeWindowState window=pe_pc_window(&ext);
    CHECK(pe_rte_fast_step(&shared.rte,&ext,&window,&shared.output)==PE_OK);
    CHECK(!shared.entries && shared.rte.drive.mode==PE_INIT);
    CHECK(pe_target_adc_configure(&shared,&request,1,0,true,true)==PE_REJECTED);
    CHECK(shared.adc.active.version==1 && shared.rte.drive.mode==PE_INIT);

    /* 冷启动时按版本构建整组系数，实际切换到末版，再申请一次。 */
    CHECK(pe_target_init(&shared,&cfg)==PE_OK);
    CHECK(pe_adc_prepare(&request,UINT32_MAX-1U,&shared.adc.active));
    shared.rte.drive.adc_version=shared.adc.active.version;
    CHECK(pe_target_adc_configure(&shared,&request,UINT32_MAX-1U,0,true,true)==PE_OK);
    CHECK(pe_target_adc_configure(&shared,&request,UINT32_MAX,0,true,true)==PE_REJECTED);
    CHECK(shared.rte.drive.adc_version==UINT32_MAX && shared.adc.active.version==UINT32_MAX);
    return 0;
}

static int adc_evidence(void)
{
    const float values[]={nextafterf(0.6f,0),0.6f,nextafterf(0.6f,1),
                          nextafterf(2.8f,0),2.8f,nextafterf(2.8f,3)};
    for (int i=0;i<6;++i) {
        PeAdcQuality q={0};
        CHECK(pe_adc_current_window(&pe_f28335_adc_board,values[i],8,&q)==(i>=2 && i<=4));
        CHECK(q.low==(i<2 ? 8 : 0) && q.high==(i==5 ? 8 : 0));
        CHECK(!q.recovery && !q.failed);
    }
    const PeDriveConfig c = ProductConfig_Default();
    PeTarget t;
    CHECK(pe_target_init(&t,&c)==PE_OK && pe_f28335_init(t.tbprd));
    PeF28335Raw r=sample();
    r.irq_us=100;
    r.adc[2]=4095;
    CHECK(pe_target_io_step(&t,&r)==PE_WAIT && !t.rte.calls && t.rte.pwm.inhibited);
    CHECK(t.input.valid_mask==0x37 && t.input.adc.saturated==8 && t.input.adc.high==8);
    CHECK(t.adc.recorded && t.adc.first.event==0 && t.adc.first_data.raw[2]==4095);
    CHECK(t.adc.frame.volts[3]>2.8f && t.input.adc.time_us==50 && !t.input.adc.failed);
    r.adc[2]=4096;
    r.irq_us+=100;
    CHECK(pe_target_io_step(&t,&r)==PE_WAIT && t.input.adc.failed==8);
    CHECK(!t.input.adc.high && !t.input.adc.low && !t.input.adc.saturated);
    CHECK(!t.adc.frame.volts[3] && t.adc.first_data.raw[2]==4095);
    r.adc[2]=0;
    r.adc[9]=4095;
    r.irq_us+=100;
    CHECK(pe_target_io_step(&t,&r)==PE_WAIT && t.input.adc.low==8);
    CHECK(t.adc.frame.volts[3]<0 && t.input.adc.bus_saturated==2 && t.input.bus_mask==1);
    CHECK(!t.rte.calls && t.adc.first.sample==1 && !t.output.request.valid);

    CHECK(!standby_adc(&t,&r));
    r.irq_us+=100;
    r.adc[2]=4095;
    CHECK(pe_target_io_step(&t,&r)==PE_OK && t.output.faults==PE_F_SENSOR);
    CHECK(t.input.valid_mask==0x37 && t.input.adc.saturated==8 && t.rte.drive.bad_phase==8);
    CHECK(t.output.mode==PE_FAILURE && !t.output.request.valid && t.rte.pwm.inhibited);
    CHECK(!t.rte.drive.phase[3].release_ok && !t.rte.drive.phase[3].confirmed);
    CHECK(t.adc.first.event==t.input.event && t.adc.first_data.raw[2]==4095);
    /* 正常就绪帧只改变一个通道，区分坏参考、超量程和负压。 */
    for (int i=0;i<5;++i) {
        PeF28335Raw x=sample();
        CHECK(pe_target_init(&t,&c)==PE_OK);
        if (i==0) { x.adc[11]=x.adc[10]; x.adc[6]=4095; }
        if (i==1) x.adc[6]=4096;
        if (i==2) x.adc[6]=4;
        if (i==3) x.adc[1]=20;
        if (i==4) x.adc[1]=4000;
        CHECK(pe_target_io_step(&t,&x)==PE_WAIT && !t.rte.acquired);
        if (i<=2) CHECK(t.input.adc.bus_failed && t.input.adc.bus_saturated==(i==0));
        if (i==3) CHECK(t.input.adc.low==1);
        if (i==4) CHECK(t.input.adc.high==1);
        pe_target_finish(&t,0);
    }
    return 0;
}

static int adc_concurrent(void)
{
    PeTarget start;
    PeF28335Raw r;
    CHECK(!standby_adc(&start,&r));
    PeTarget t=start;
    /* 原码值不变也可完成下一次转换。只在实际取得并消费新样本时更新历史。 */
    /* 从已校零的待机快照准备切版，质量门只读取本拍原码。 */
    PeCalibration q={1,1,1,true,PE_EDIT,0.25f,{{1,1,2,2}},0};
    CHECK(pe_calibrate(&t.rte,q)==PE_IDLE);
    q.action=PE_APPLY; ++q.id;
    CHECK(pe_calibrate(&t.rte,q)==PE_READY);
    for (int k=0;k<7;++k) {
        PeTarget trial=t;
        PeF28335Raw x=r;
        x.irq_us+=100;
        if (k==1) x.adc[11]=x.adc[10];
        if (k==2) x.adc[1]=4095;
        if (k==3) x.adc[1]=40;
        if (k==4) x.adc[1]=4000;
        if (k==5) x.adc[1]=4096;
        if (k==6) x.adc[6]=4;
        CHECK(pe_target_io_step(&trial,&x)==PE_OK);
        pe_target_finish(&trial,0);
        CHECK(trial.rte.cal.status==(k?PE_DENIED:PE_APPLIED));
        CHECK(trial.rte.active.version==(k?1U:2U) && trial.rte.pwm.inhibited);
        if (!k) CHECK(trial.rte.cal.applied_event==trial.input.event && !trial.output.faults);
    }
    t=start;
    PeF28335Raw same=r;
    same.irq_us+=100;
    CHECK(pe_target_io_step(&t,&same)==PE_OK && !t.output.faults);
    CHECK(t.samples==start.samples+1U && t.rte.drive.adc_sample==t.samples);
    CHECK(t.rte.sample==t.samples && t.adc_misses==start.adc_misses);
    t=start;
    PeF28335Raw bad=r;
    bad.irq_us+=100;
    bad.adc[2]=4095; /* U 不可信 */
    bad.adc[1]+=1100; /* A 相有效，超过 18 A */
    CHECK(pe_target_io_step(&t,&bad)==PE_OK && t.output.mode==PE_FAILURE);
    CHECK(t.output.faults==(PE_F_SENSOR|PE_F_PHASE));
    CHECK(t.rte.drive.bad_phase==8 && t.rte.drive.over_phase==1 && !t.output.request.valid);
    CHECK(t.rte.drive.phase[0].confirmed && !t.rte.drive.phase[3].confirmed);
    CHECK(t.adc.first_data.raw[1]==bad.adc[1] && t.adc.first.saturated==8);
    CHECK(!t.rte.drive.phase[3].release_ok && t.rte.pwm.inhibited);
    PeDriveInput in=t.input;
    PeWindowState w=pe_pc_window(&in);
    PeDriveOutput out;
    const uint32_t calls=t.rte.calls;
    CHECK(pe_rte_fast_step(&t.rte,&in,&w,&out)==PE_DUPLICATE && t.rte.calls==calls);
    CHECK(!out.request.valid && t.rte.pwm.inhibited);

    /* 可信电流恢复到安全值，但 BSW 尚未给出 U 的窗口恢复证据。 */
    PeDriveInput good=start.input;
    for (int k=0;k<4;++k) {
        ++good.event; ++good.sample;
        good.adc.event=good.event;
        good.adc.sample=good.sample;
        good.time.sample_us[0]+=100;
        good.time.sample_us[1]+=100;
        good.time.position_us+=100;
        good.adc.time_us=good.time.sample_us[0];
        good.adc.recovery=k ? 255U : 247U;
        out=(PeDriveOutput){0};
        CtrlSw_Check(&t.rte.drive,&t.rte.active,&good,&out);
        CHECK(t.rte.drive.phase[3].release_ok==(k==3));
        CHECK(t.rte.drive.latched==(PE_F_PHASE|PE_F_SENSOR));
    }
    for (int j=0;j<7;++j) {
        t=start;
        in=t.input;
        if (j==0) ++in.adc.event;
        if (j==1) ++in.adc.sample;
        if (j==2) ++in.adc.instance;
        if (j==3) ++in.adc.time_us;
        if (j==4) ++in.adc.version;
        if (j==5) in.adc.version=0;
        if (j==6) { /* 同一个 ADC 样本号，只有事件号增长。 */
            ++in.event; ++in.adc.event;
        }
        if (j!=6) t.rte.drive.adc_seen=false;
        CHECK(CtrlSw_Exec(&t.rte.drive,&t.rte.active,&in,false,&out)==PE_OK);
        CHECK((out.faults&(PE_F_FRAME|PE_F_SENSOR))==(PE_F_FRAME|PE_F_SENSOR));
        CHECK(out.mode==PE_FAILURE && !out.request.valid && !t.rte.drive.phase[0].release_ok);
    }
    t=start;
    bad=r;
    bad.irq_us+=100;
    bad.adc_ready=false;
    CHECK(pe_target_io_step(&t,&bad)==PE_OK && (t.output.faults&PE_F_FRAME));
    CHECK(t.rte.pwm.inhibited && !t.output.request.valid && t.output.mode==PE_FAILURE);
    CHECK(t.adc_misses==start.adc_misses+1U && t.samples==start.samples);
    CHECK(t.rte.drive.adc_sample==start.rte.drive.adc_sample);
    CHECK(t.input.adc.reason==PE_ADC_MISSING && !t.input.adc.received && !t.adc.frame.scale);
    CHECK(!t.input.sample && !t.adc.first_data.raw[1] && !t.input.adc.saturated);
    bad.irq_us+=100;
    bad.adc_ready=true;
    CHECK(pe_target_io_step(&t,&bad)==PE_OK && t.output.mode==PE_FAILURE);
    CHECK((t.output.faults&PE_F_FRAME) && t.rte.pwm.inhibited);
    CHECK(t.rte.drive.adc_sample==start.samples+1U && t.adc_misses==start.adc_misses+1U);
    CHECK(!t.input.adc.reason && !t.output.request.valid && t.adc.first.reason==PE_ADC_MISSING);
    t=start;
    bad=r;
    bad.irq_us+=100;
    bad.adc[8]=4095;
    CHECK(pe_target_io_step(&t,&bad)==PE_OK && t.dc_current_valid==1);
    CHECK(t.input.adc.saturated==128 && !t.output.faults && t.input.valid_mask==63);
    for (int k=0;k<3;++k) {
        PeDrive copy=start.rte.drive;
        in=start.input;
        ++in.event; ++in.sample; in.adc.event=in.event; in.adc.sample=in.sample;
        in.time.position_us+=100;
        if (k==0) in.instance++;
        if (k==1) in.time.sample_us[1]++;
        if (k==2) in.adc.reason=PE_ADC_REFERENCE;
        out=(PeDriveOutput){0};
        CHECK(!CtrlSw_Check(&copy,&start.rte.active,&in,&out));
        CHECK(out.faults&PE_F_SENSOR);
        if (k<2) CHECK((out.faults&PE_F_FRAME) && copy.adc_sample==start.rte.drive.adc_sample);
        else CHECK(out.faults&PE_F_BUS);
    }

    /* 工程帧已接纳后首次切原始采样，未绑定的版本不能直接沿用。 */
    const PeDriveConfig cfg=ProductConfig_Default();
    PeTarget mixed;
    CHECK(pe_target_init(&mixed,&cfg)==PE_OK);
    PeDriveInput ext=pe_pc_frame(&mixed.rte,0,0,test_bus,3);
    CHECK(pe_target_pwm_step(&mixed,0,&ext)==PE_OK && !mixed.output.faults);
    PeF28335Raw raw=r;
    raw.irq_us=100;
    CHECK(pe_target_io_step(&mixed,&raw)==PE_OK && (mixed.output.faults&PE_F_FRAME));
    CHECK(!mixed.output.request.valid && mixed.rte.drive.adc_version==0);
    /* 原始流中插入同版本、下一样本的帧。回到板级流时计数器会给出相同样本号。 */
    mixed=start;
    raw=r;
    raw.irq_us+=100;
    ext=pe_pc_frame(&mixed.rte,mixed.entries,raw.irq_us,test_bus,3);
    ext.sample=mixed.samples+1;
    ext.adc=(PeAdcQuality){.instance=ext.instance,.version=mixed.rte.drive.adc_version,
        .event=ext.event,.sample=ext.sample,.time_us=raw.irq_us,.received=255,
        .recovery=255,.offsets_ready=true};
    ext.mechanical=mixed.input.mechanical;
    CHECK(pe_target_pwm_step(&mixed,raw.irq_us,&ext)==PE_OK && !mixed.output.faults);
    CHECK(mixed.rte.drive.adc_sample==ext.sample);
    CHECK(pe_target_io_step(&mixed,&raw)==PE_OK && (mixed.output.faults&PE_F_FRAME));
    CHECK(mixed.samples==ext.sample && !mixed.output.request.valid);
    return 0;
}

#if PE_INTEGRATION_TEST
TestPie PieCtrlRegs;
TestVector PieVectTable;
unsigned IER, IFR, interrupts=1, watchdog=1, pll, divider;
static bool clock_conflict;

void InitPieCtrl(void)
{
    PieCtrlRegs=(TestPie){0};
    IER=IFR=0xffffU;
}

void InitPieVectTable(void)
{
    PieVectTable=(TestVector){0};
    /* 仅模拟外设时钟冲突，不修改目标实例或控制许可。 */
    if (clock_conflict) SysCtrlRegs.PCLKCR0.bit.TBCLKSYNC=1;
}

int IT_board_check(PeTarget *t, const volatile uint32_t *idle, void (*background)(void))
{
    CHECK(!watchdog && pll==10 && divider==2 && !IFR && *idle==0);
    CHECK(SysCtrlRegs.PCLKCR3.bit.CPUTIMER2ENCLK==1 && timer.TCR.bit.TIE==0);
    CHECK(timer.PRD.all==UINT32_MAX && timer.TPR.all==149 && !timer.TPRH.all && timer.TCR.bit.TRB);
    if (clock_conflict) {
        CHECK(t->status==PE_INVALID && t->rte.pwm.inhibited && (t->output.faults&PE_F_CONFIG));
        CHECK(!IER && !interrupts && !PieVectTable.EPWM1_INT && timer.TCR.bit.TSS);
        return 0;
    }
    CHECK(t->status==PE_WAIT && t->rte.pwm.inhibited && t->tbprd==7500);
    CHECK(PieVectTable.EPWM1_INT==Isr_PwmIsr && interrupts && IER==M_INT3);
    CHECK(SysCtrlRegs.PCLKCR0.bit.TBCLKSYNC && !timer.TCR.bit.TSS);
    CHECK(EPwm1Regs.ETSEL.bit.INTSEL==ET_CTR_ZERO && EPwm1Regs.ETSEL.bit.INTEN);
    CHECK(EPwm1Regs.ETPS.bit.INTPRD==ET_1ST && PieCtrlRegs.PIEIER3.bit.INTx1);
    background();
    CHECK(*idle==1 && !t->entries);
    const PeCalibration edit={1,1,1,true,PE_EDIT,0.3f,{{2,2,2,2}},0};
    CHECK(pe_cal_request(&t->rte,edit)==PE_QUEUED);
    /* 从安装好的中断向量进入。ISR 不处理后台的 QUEUED 请求。 */
    setup_sample();
    EPwm1Regs.ETCLR.bit.INT=0;
    PieCtrlRegs.PIEACK.all=0;
    timer.TIM.all=UINT32_MAX-99U;
    PieVectTable.EPWM1_INT();
    CHECK(t->input.now_us==100 && t->entries==1 && t->completed==1 && !t->input.command.enable);
    CHECK(transfers==2 && t->input.valid_mask==63 && t->input.bus_mask==3);
    CHECK(t->rte.cal.status==PE_QUEUED && t->rte.pwm.inhibited && *idle==1);
    CHECK(EPwm1Regs.ETCLR.bit.INT && PieCtrlRegs.PIEACK.all==PIEACK_GROUP3);
    for (int i=0;i<6;++i) CHECK(phases[i]->AQCSFRC.all==5 && phases[i]->CMPA.half.CMPA==3750);
    background();
    CHECK(t->rte.cal.status==PE_IDLE && *idle==2 && t->rte.cal.pending.machine.resistance==0.3f);
    background();
    CHECK(*idle==3 && t->rte.active.version==1 && t->rte.active.machine.resistance==0.1f);
    setup_sample();
    EPwm1Regs.ETCLR.bit.INT=0;
    PieCtrlRegs.PIEACK.all=0;
    EPwm6Regs.TZFLG.bit.OST=1;
    timer.TIM.all=UINT32_MAX-199U;
    PieVectTable.EPWM1_INT();
    CHECK(transfers==2 && EPwm1Regs.ETCLR.bit.INT && PieCtrlRegs.PIEACK.all==PIEACK_GROUP3);
    CHECK(t->input.now_us==200 && t->entries==2 && t->trip_phases==32 && t->rte.drive.trip_bridge==2);
    CHECK((t->output.faults&PE_F_TRIP) && t->rte.pwm.inhibited && EPwm6Regs.TZFLG.bit.OST);
    const PeDriveConfig reset=ProductConfig_Default();
    CHECK(pe_target_init(t,&reset)==PE_OK);
    EPwm6Regs.TZFLG.bit.OST=0;
    setup_sample();
    AdcRegs.ADCST.bit.INT_SEQ1=0;
    PieVectTable.EPWM1_INT();
    CHECK(t->status==PE_WAIT && t->rte.pwm.inhibited && !t->completed);
    return 0;
}
#endif

int main(int argc, char **argv)
{
    if (argc == 2) {
#if PE_INTEGRATION_TEST
        if (!strcmp(argv[1], "board") || !strcmp(argv[1], "clock_conflict")) {
            clock_conflict=!strcmp(argv[1], "clock_conflict");
            return IT_board_start();
        }
#endif
        if (!strcmp(argv[1], "adc_sources")) return adc_sources();
        if (!strcmp(argv[1], "adc_switch")) return adc_switch();
        if (!strcmp(argv[1], "adc_evidence")) return adc_evidence();
        if (!strcmp(argv[1], "adc_concurrent")) return adc_concurrent();
        if (!strcmp(argv[1], "acquisition")) return acquisition();
        if (!strcmp(argv[1], "overlap")) return overlap();
        if (!strcmp(argv[1], "resolver")) return resolver();
        if (!strcmp(argv[1], "rdc_faults")) return rdc_faults();
        if (!strcmp(argv[1], "zero")) return zero();
        if (!strcmp(argv[1], "zero_fail")) return zero_fail();
        if (!strcmp(argv[1], "pwm")) return pwm();
        if (!strcmp(argv[1], "trips")) return trips();
    }
    return 1;
}
