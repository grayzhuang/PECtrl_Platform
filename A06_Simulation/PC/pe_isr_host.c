/* SPDX-License-Identifier: Apache-2.0 */
#include "pe_isr_host.h"
#include <math.h>
#include <string.h>
#include <float.h>

bool pe_isr_adc_start(PeTarget *t, const double a[4])
{
    if (!t || !t->rte.initialized || t->entries || !a ||
        !(a[0] == 0 || a[0] == 1) || !(a[1] == 0 || a[1] == 1) ||
        !(a[2] >= 0 && a[2] < 4095) || !(a[3] > 0 && a[3] <= FLT_MAX)) return false;
    if (a[0] == 0 && a[1] == 0 && a[2] == 0 && a[3] == 1 && t->adc.active.version == 1)
        return true;
    const PeAdcConfig c = {a[0] ? PE_ADC_MANUAL : PE_ADC_AUTO,
                            a[1] ? PE_ADC_MANUAL : PE_ADC_AUTO, (float)a[2], (float)a[3]};
    return pe_target_adc_configure(t, &c, t->adc.active.version, 0, true, true) == PE_OK;
}

/* 模拟前端以 0..3 V 对应 12 位 ADC。五个码的公共地偏移与通道零点均为合成值。
 * 这里只做传感器正向映射，地/参考校正及零偏扣除由固件执行。 */
static uint16_t adc(double volts)
{
    if (!isfinite(volts)) return 4095;
    const double code = 5 + floor(volts*(4095.0/3.0) + 0.5);
    return code <= 0 ? 0 : code >= 4095 ? 4095 : (uint16_t)code;
}

static void sample_raw(const PeTarget *t, const PeIsrOptions *opt, const double *u,
                       uint32_t k, PeF28335Raw *raw)
{
    /* 模型零时刻对应第一过零中断，初始锁存值来自静止、无流的前一峰值。 */
    raw->irq_us = (k+1U)*t->rte.active.config.period_us;
    raw->inhibited = !t->rte.pwm.accepted;
    raw->position_status = PE_RDC_TIMEOUT;
    if (isfinite(u[6]) && k != opt->rdc_timeout_at) {
        const double turn = u[6] / 6.2831853071795864769;
        const uint16_t angle = (uint16_t)floor((turn-floor(turn))*4096.0 + 0.5);
        const uint16_t high = (angle + 4025U) & 4095U;
        const uint16_t low = k == opt->rdc_fault_at ? PE_RDC_LOS : 0;
        pe_f28335_decode_position(raw,high,low);
        raw->position_status = PE_RDC_OK;
    }
    raw->adc_ready = k != opt->adc_miss_at;
    if (!raw->adc_ready) return;
    /* ADCRESULT0..11 的引脚顺序与 PC 输入 ABCUVW 顺序不同。 */
    const uint16_t pin[6] = {1,0,4,2,3,5};
    const double mid[8] = {1.654,1.647,1.656,1.645,1.657,1.644,1.652,1.649};
    for (int i = 0; i < 6; ++i) {
        const double v = mid[i] + u[i]/24.99;
        raw->adc[pin[i]] = ((uint16_t)u[9] & (1U << i)) ? adc(v) : 4095;
    }
    if (k == opt->bad_zero_at) raw->adc[1] = adc(1.72);
    raw->adc[6] = adc(opt->dc[0]/99.920457);
    raw->adc[9] = adc(opt->dc[1]/99.920457);
    /* 正常峰值处三上管均关断。封锁时按理想反并联二极管的反向续流估计母线电流。
     * 两路仅参与启动校零与观测，不作为控制反馈。 */
    for (int j = 0; j < 2; ++j) {
        double current = 0;
        if (raw->inhibited)
            for (int i = 0; i < 3; ++i) current += fmin(0,u[j*3+i]);
        raw->adc[7+j] = adc(mid[6+j] + current/24.99);
    }
    raw->adc[10] = adc(0);
    raw->adc[11] = adc(2.048);
}

/* 仅表示六路影子比较值写入虚拟窗口。活动值和门极由对象模型按外设事件处理。 */
static uint32_t virtual_write(const uint16_t compare[6], uint16_t *written)
{
    for (int i = 0; i < 6; ++i) if (!compare[i]) return PE_F_DRIVER;
    *written = 63;
    return 0;
}

static void axes(float *dst, PeAxes a)
{
    memcpy(dst, a.x, sizeof a.x);
}

/* 从控制器留存的读点、候选和正式状态取数，不调用算法。掩码与序号保持整数。 */
static void observe(const PeTarget *t, const PeF28335Raw *raw, bool had_offsets,
                    uint16_t trips, bool late, float *d, uint32_t *e)
{
    const PeDriveRte *r = &t->rte;
    const PeDriveInput *in = &t->input;
    const PeDriveOutput *out = &t->output;
    const PeSpeed *speed = &r->drive.speed;
    d[PE_DIAG_SPEED_FBK] = out->speed_feedback;
    d[PE_DIAG_SPEED_NOW] = out->motion.rpm;
    d[PE_DIAG_OMEGA] = out->motion.omega;
    d[PE_DIAG_ANGLE] = out->motion.angle;
    d[PE_DIAG_SPEED_RAMP] = speed->ramp;
    d[PE_DIAG_SPEED_INTEGRAL] = speed->integral;
    d[PE_DIAG_TORQUE_HOLD] = speed->torque;
    d[PE_DIAG_TORQUE_READ] = out->command.torque_read;
    d[PE_DIAG_TORQUE_EST] = out->command.point.estimate;
    d[PE_DIAG_SCALE] = out->modulation.scale;
    d[PE_DIAG_SPAN_ABC] = out->modulation.span[0];
    d[PE_DIAG_SPAN_UVW] = out->modulation.span[1];
    axes(d + PE_DIAG_I_REF_MD, out->command.point.current);
    axes(d + PE_DIAG_I_FBK_MD, out->feedback);
    axes(d + PE_DIAG_U_RAW_MD, out->control.raw);
    axes(d + PE_DIAG_U_FF_MD, out->control.feedforward);
    axes(d + PE_DIAG_U_CMD_MD, out->control.voltage);
    axes(d + PE_DIAG_INT_OLD_MD, out->old);
    axes(d + PE_DIAG_INT_CAND_MD, out->control.next);
    axes(d + PE_DIAG_INT_STATE_MD, r->drive.current.integral);

    e[PE_EVT_INSTANCE] = in->instance;
    e[PE_EVT_EVENT] = in->event;
    e[PE_EVT_SAMPLE] = in->sample;
    e[PE_EVT_VERSION] = r->active.version;
    e[PE_EVT_MODE] = out->mode;
    e[PE_EVT_FAULTS] = out->faults;
    e[PE_EVT_SPEED_DUE] = t->status == PE_OK && r->speed_due;
    e[PE_EVT_SPEED_CALLED] = out->speed_called;
    e[PE_EVT_SPEED_VALID] = speed->valid;
    e[PE_EVT_SPEED_UPDATED] = out->speed_called && speed->valid && speed->event == in->event;
    e[PE_EVT_TORQUE_ORIGIN] = out->command.origin;
    e[PE_EVT_CMD_VALID] = out->command.valid;
    e[PE_EVT_CMD_EVENT] = out->command.event;
    e[PE_EVT_LOOP_CALLED] = out->loop_called;
    e[PE_EVT_INTEGRATED] = out->loop_called && out->request.valid && !out->unresolved;
    e[PE_EVT_LIMIT_MASK] = out->control.limited;
    e[PE_EVT_UNRESOLVED] = out->unresolved;
    e[PE_EVT_REQUEST] = out->request.valid;
    e[PE_EVT_WRITTEN] = r->pwm.written;
    e[PE_EVT_ACCEPTED] = r->pwm.accepted;
    e[PE_EVT_LOAD_ID] = in->time.load_id;
    e[PE_EVT_ASW_CALLS] = r->calls;
    e[PE_EVT_SUBMISSIONS] = r->submissions;
    e[PE_EVT_SAMPLE_US] = in->time.sample_us[0];
    e[PE_EVT_POSITION_US] = in->time.position_us;
    e[PE_EVT_LOAD_US] = in->time.load_us;
    e[PE_EVT_CENTER_US] = in->time.center_us[0];
    e[PE_EVT_TRIP_EXIT] = trips;
    e[PE_EVT_OVERRUN] = late;
    e[PE_EVT_MOTION_READY] = out->motion.ready;
    e[PE_EVT_WAITING] = out->waiting;
    e[PE_EVT_SPEED_MODE] = in->command.source == PE_SPEED;
    for (int i = 0; i < 6; ++i) {
        d[PE_DIAG_ADC_I_A+i] = in->phase.x[i];
        e[PE_EVT_CMP_A+i] = r->pwm.compare[i];
    }
    for (int i = 0; i < 2; ++i) {
        d[PE_DIAG_ADC_I_DC1+i] = t->dc_current[i];
        d[PE_DIAG_ADC_V_DC1+i] = in->dc[i];
    }
    d[PE_DIAG_RDC_ANGLE] = in->mechanical;
    for (int i = 0; i < 8; ++i) d[PE_DIAG_OFFSET_A+i] = t->zero.offset[i];
    e[PE_EVT_RAW_IO] = raw != NULL;
    e[PE_EVT_ADC_READY] = raw && raw->adc_ready;
    for (int i = 0; i < 12; ++i) e[PE_EVT_ADC0+i] = raw ? raw->adc[i] : 0;
    e[PE_EVT_RDC_WORD] = raw ? raw->position_word : 0;
    e[PE_EVT_RDC_STATUS] = raw ? raw->position_status : 0;
    e[PE_EVT_RDC_FAULT] = raw ? raw->rdc_fault : 0;
    e[PE_EVT_RDC_FLAGS] = t->rdc.fault;
    e[PE_EVT_POSITION_VALID] = in->position_valid;
    e[PE_EVT_PHASE_VALID] = in->valid_mask;
    e[PE_EVT_BUS_VALID] = in->bus_mask;
    e[PE_EVT_IDC_VALID] = t->dc_current_valid;
    e[PE_EVT_ZERO_COUNT] = t->zero.count;
    e[PE_EVT_ZERO_READY] = t->zero.ready;
    e[PE_EVT_ZERO_REASON] = t->zero.reason;
    e[PE_EVT_ZERO_BAD] = t->zero.bad_channels;
    e[PE_EVT_OFFSETS_USED] = raw && had_offsets && in->present && in->valid_mask == 63;
    e[PE_EVT_SELF_TEST] = in->self_test_ok;
    e[PE_EVT_ENABLE] = in->command.enable;
    e[PE_EVT_ADC_MISSES] = t->adc_misses;
    const PeAdcQuality *q = &in->adc;
    const PeAdcData *f = &t->adc.frame;
    d[PE_DIAG_ADC_ZERO_CODE] = raw ? f->zero_code : 0;
    d[PE_DIAG_ADC_GAIN] = raw ? f->gain : 0;
    d[PE_DIAG_ADC_SCALE] = raw ? f->scale : 0;
    for (int i = 0; i < 10; ++i) d[PE_DIAG_ADC_V_A+i] = raw ? f->volts[i] : 0;
    e[PE_EVT_ADC_VERSION] = q->version;
    e[PE_EVT_ADC_MANUAL] = raw ? f->manual : 0;
    e[PE_EVT_ADC_RECEIVED] = q->received;
    e[PE_EVT_ADC_SATURATED] = q->saturated;
    e[PE_EVT_ADC_LOW] = q->low;
    e[PE_EVT_ADC_HIGH] = q->high;
    e[PE_EVT_ADC_FAILED] = q->failed;
    e[PE_EVT_ADC_RECOVERY] = q->recovery;
    e[PE_EVT_ADC_BUS_SAT] = q->bus_saturated;
    e[PE_EVT_ADC_BUS_FAIL] = q->bus_failed;
    e[PE_EVT_ADC_REASON] = q->reason;
    e[PE_EVT_ADC_FIRST] = t->adc.recorded;
    e[PE_EVT_ADC_FIRST_EVENT] = t->adc.first.event;
    e[PE_EVT_ADC_FIRST_SAMPLE] = t->adc.first.sample;
    e[PE_EVT_ADC_FIRST_REASON] = t->adc.first.reason;
}

bool pe_isr_host_step(PeTarget *t, const PeIsrOptions *opt,
                      const double samples[PE_REPLAY_INPUTS], double control[PE_REPLAY_OUTPUTS],
                      float Diag[PE_DIAG_COUNT], uint32_t event[PE_EVT_COUNT])
{
    if (!t || !opt || !samples || !control || !t->rte.initialized || t->busy) return false;
    PeDriveInput in = {0};
    PeF28335Raw raw = {0};
    const uint32_t k = t->entries;
    const bool had_offsets = t->zero.ready;
    if (opt->raw_io) {
        if (!opt->board_timing || samples[10]!=0 ||
            (samples[8]!=0 && samples[8]!=1) || !(samples[9]>=0 && samples[9]<=63) ||
            floor(samples[9])!=samples[9]) return false;
        sample_raw(t,opt,samples,k,&raw);
        if (!k)
            for (int i = 0; i < 6; ++i) t->rte.pwm.compare[i] = t->tbprd/2U;
        in.command.enable = samples[8]!=0;
        in.command.target = (float)samples[7];
        in.command.source = PE_TORQUE;
    } else {
        if (!pe_replay_input(&t->rte,k,samples,&in)) return false;
        in.inhibited = !t->rte.pwm.accepted;
        if (opt->board_timing) {
            const uint32_t period = t->rte.active.config.period_us;
            in.time.sample_us[0] = in.time.sample_us[1] = in.now_us - period/2U;
            in.time.load_us = in.now_us + period;
            in.time.center_us[0] = in.time.center_us[1] = in.time.load_us + period/2U;
        }
    }
    if (opt->speed_mode) in.command.source = PE_SPEED;
    /* 工程量入口仅供理想对照，原始码路径由产品服务执行换算与校零。 */
    t->write = virtual_write;
    const PeStatus status = opt->raw_io ? pe_target_virtual_step(t,&raw,&in.command) :
                                         pe_target_pwm_step(t,in.now_us,&in);
    t->write = NULL;
    const uint16_t trips = opt->exit_trip_at == k ? 1 : 0;
    const bool late = opt->overrun_at == k;
    pe_target_finish(t, trips, late);
    if (status != PE_OK && status != PE_WAIT && status != PE_REJECTED) return false;
    pe_replay_output(&t->rte, &t->output, control);
    /* 影子寄存器在未写入时保留原值，首次写入前为半周期。许可独立撤销。 */
    if (opt->raw_io) {
        for (int i = 0; i < 6; ++i)
            control[i] = (double)t->rte.pwm.compare[i]/t->tbprd;
    }
    if (Diag && event) observe(t,opt->raw_io ? &raw : NULL,had_offsets,trips,late,Diag,event);
    return true;
}
