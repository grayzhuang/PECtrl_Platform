/* SPDX-License-Identifier: Apache-2.0 */
#ifndef PE_ISR_HOST_H
#define PE_ISR_HOST_H

#include "pe_target.h"
#include "pe_replay.h"

/* 本次构建的端口目录。MATLAB 按名称、单位与顺序读取，不能跨版本按列号解码。 */
typedef enum {
    PE_DIAG_SPEED_FBK, /* rpm */
    PE_DIAG_SPEED_NOW, /* rpm */
    PE_DIAG_OMEGA, /* rad_s */
    PE_DIAG_ANGLE, /* rad */
    PE_DIAG_SPEED_RAMP, /* rpm */
    PE_DIAG_SPEED_INTEGRAL, /* Nm */
    PE_DIAG_TORQUE_HOLD, /* Nm */
    PE_DIAG_TORQUE_READ, /* Nm */
    PE_DIAG_TORQUE_EST, /* Nm */
    PE_DIAG_SCALE, /* 1 */
    PE_DIAG_SPAN_ABC, /* V */
    PE_DIAG_SPAN_UVW, /* V */
    PE_DIAG_I_REF_MD, /* A */
    PE_DIAG_I_REF_MQ, /* A */
    PE_DIAG_I_REF_DD, /* A */
    PE_DIAG_I_REF_DQ, /* A */
    PE_DIAG_I_FBK_MD, /* A */
    PE_DIAG_I_FBK_MQ, /* A */
    PE_DIAG_I_FBK_DD, /* A */
    PE_DIAG_I_FBK_DQ, /* A */
    PE_DIAG_U_RAW_MD, /* V */
    PE_DIAG_U_RAW_MQ, /* V */
    PE_DIAG_U_RAW_DD, /* V */
    PE_DIAG_U_RAW_DQ, /* V */
    PE_DIAG_U_FF_MD, /* V */
    PE_DIAG_U_FF_MQ, /* V */
    PE_DIAG_U_FF_DD, /* V */
    PE_DIAG_U_FF_DQ, /* V */
    PE_DIAG_U_CMD_MD, /* V */
    PE_DIAG_U_CMD_MQ, /* V */
    PE_DIAG_U_CMD_DD, /* V */
    PE_DIAG_U_CMD_DQ, /* V */
    PE_DIAG_INT_OLD_MD, /* V */
    PE_DIAG_INT_OLD_MQ, /* V */
    PE_DIAG_INT_OLD_DD, /* V */
    PE_DIAG_INT_OLD_DQ, /* V */
    PE_DIAG_INT_CAND_MD, /* V */
    PE_DIAG_INT_CAND_MQ, /* V */
    PE_DIAG_INT_CAND_DD, /* V */
    PE_DIAG_INT_CAND_DQ, /* V */
    PE_DIAG_INT_STATE_MD, /* V */
    PE_DIAG_INT_STATE_MQ, /* V */
    PE_DIAG_INT_STATE_DD, /* V */
    PE_DIAG_INT_STATE_DQ, /* V */
    PE_DIAG_ADC_I_A, /* A */
    PE_DIAG_ADC_I_B, /* A */
    PE_DIAG_ADC_I_C, /* A */
    PE_DIAG_ADC_I_U, /* A */
    PE_DIAG_ADC_I_V, /* A */
    PE_DIAG_ADC_I_W, /* A */
    PE_DIAG_ADC_I_DC1, /* A */
    PE_DIAG_ADC_I_DC2, /* A */
    PE_DIAG_ADC_V_DC1, /* V */
    PE_DIAG_ADC_V_DC2, /* V */
    PE_DIAG_RDC_ANGLE, /* rad */
    PE_DIAG_OFFSET_A, /* V */
    PE_DIAG_OFFSET_B, /* V */
    PE_DIAG_OFFSET_C, /* V */
    PE_DIAG_OFFSET_U, /* V */
    PE_DIAG_OFFSET_V, /* V */
    PE_DIAG_OFFSET_W, /* V */
    PE_DIAG_OFFSET_DC1, /* V */
    PE_DIAG_OFFSET_DC2, /* V */
    PE_DIAG_ADC_ZERO_CODE, /* code */
    PE_DIAG_ADC_GAIN, /* 1 */
    PE_DIAG_ADC_SCALE, /* V_code */
    PE_DIAG_ADC_V_A, /* V */
    PE_DIAG_ADC_V_B, /* V */
    PE_DIAG_ADC_V_C, /* V */
    PE_DIAG_ADC_V_U, /* V */
    PE_DIAG_ADC_V_V, /* V */
    PE_DIAG_ADC_V_W, /* V */
    PE_DIAG_ADC_V_IDC1, /* V */
    PE_DIAG_ADC_V_IDC2, /* V */
    PE_DIAG_ADC_V_BUS1, /* V */
    PE_DIAG_ADC_V_BUS2, /* V */
    PE_DIAG_COUNT
} PeDiagIndex;

typedef enum {
    PE_EVT_INSTANCE,
    PE_EVT_EVENT,
    PE_EVT_SAMPLE,
    PE_EVT_VERSION,
    PE_EVT_MODE,
    PE_EVT_FAULTS,
    PE_EVT_SPEED_DUE,
    PE_EVT_SPEED_CALLED,
    PE_EVT_SPEED_VALID,
    PE_EVT_SPEED_UPDATED,
    PE_EVT_TORQUE_ORIGIN,
    PE_EVT_CMD_VALID,
    PE_EVT_CMD_EVENT,
    PE_EVT_LOOP_CALLED,
    PE_EVT_INTEGRATED,
    PE_EVT_LIMIT_MASK,
    PE_EVT_UNRESOLVED,
    PE_EVT_REQUEST,
    PE_EVT_WRITTEN,
    PE_EVT_ACCEPTED,
    PE_EVT_LOAD_ID,
    PE_EVT_ASW_CALLS,
    PE_EVT_SUBMISSIONS,
    PE_EVT_SAMPLE_US,
    PE_EVT_POSITION_US,
    PE_EVT_LOAD_US,
    PE_EVT_CENTER_US,
    PE_EVT_TRIP_EXIT,
    PE_EVT_OVERRUN,
    PE_EVT_MOTION_READY,
    PE_EVT_WAITING,
    PE_EVT_SPEED_MODE,
    PE_EVT_RAW_IO,
    PE_EVT_ADC_READY,
    PE_EVT_ADC0,
    PE_EVT_ADC1,
    PE_EVT_ADC2,
    PE_EVT_ADC3,
    PE_EVT_ADC4,
    PE_EVT_ADC5,
    PE_EVT_ADC6,
    PE_EVT_ADC7,
    PE_EVT_ADC8,
    PE_EVT_ADC9,
    PE_EVT_ADC10,
    PE_EVT_ADC11,
    PE_EVT_RDC_WORD,
    PE_EVT_RDC_STATUS,
    PE_EVT_RDC_FAULT,
    PE_EVT_RDC_FLAGS,
    PE_EVT_POSITION_VALID,
    PE_EVT_PHASE_VALID,
    PE_EVT_BUS_VALID,
    PE_EVT_IDC_VALID,
    PE_EVT_ZERO_COUNT,
    PE_EVT_ZERO_READY,
    PE_EVT_ZERO_REASON,
    PE_EVT_ZERO_BAD,
    PE_EVT_OFFSETS_USED,
    PE_EVT_SELF_TEST,
    PE_EVT_ENABLE,
    PE_EVT_ADC_MISSES,
    PE_EVT_CMP_A,
    PE_EVT_CMP_B,
    PE_EVT_CMP_C,
    PE_EVT_CMP_U,
    PE_EVT_CMP_V,
    PE_EVT_CMP_W,
    PE_EVT_ADC_VERSION,
    PE_EVT_ADC_MANUAL,
    PE_EVT_ADC_RECEIVED,
    PE_EVT_ADC_SATURATED,
    PE_EVT_ADC_LOW,
    PE_EVT_ADC_HIGH,
    PE_EVT_ADC_FAILED,
    PE_EVT_ADC_RECOVERY,
    PE_EVT_ADC_BUS_SAT,
    PE_EVT_ADC_BUS_FAIL,
    PE_EVT_ADC_REASON,
    PE_EVT_ADC_FIRST,
    PE_EVT_ADC_FIRST_EVENT,
    PE_EVT_ADC_FIRST_SAMPLE,
    PE_EVT_ADC_FIRST_REASON,
    PE_EVT_COUNT
} PeEventIndex;

/* 主机事件输入。故障注入作用于交接后的退出复核，-1 表示不注入。 */
typedef struct {
    bool speed_mode, board_timing;
    double exit_trip_at, overrun_at;
    bool raw_io;
    double dc[2]; /* 理想直流电源电压，V */
    double adc_miss_at, rdc_timeout_at, rdc_fault_at, bad_zero_at;
} PeIsrOptions;

/* 原始帧启动参数依次为手动零码开关、手动倍率开关、零码、倍率。 */
bool pe_isr_adc_start(PeTarget *target, const double options[4]);

bool pe_isr_host_step(PeTarget *target, const PeIsrOptions *options,
                      const double samples[PE_REPLAY_INPUTS], double control[PE_REPLAY_OUTPUTS],
                      float Diag[PE_DIAG_COUNT], uint32_t event[PE_EVT_COUNT]);
#endif
