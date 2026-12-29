/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file PC_PWM_ISR.h
 * @brief PC 虚拟外设的采样编码、板级 ISR 调度及观测导出接口。
 */

#ifndef PC_PWM_ISR_H
#define PC_PWM_ISR_H

#include "F28335_Target.h"
#include "Drive_Replay.h"

/* 本次构建的端口目录。MATLAB 按名称、单位与顺序读取，不能跨版本按列号解码。 */
typedef enum {
    PE_DIAG_SPEED_FBK, /* rpm */
    PE_DIAG_SPEED_NOW, /* rpm */
    PE_DIAG_OMEGA_ELEC, /* rad_s */
    PE_DIAG_THETA_ELEC, /* rad */
    PE_DIAG_SPEED_RAMP, /* rpm */
    PE_DIAG_SPEED_INTEGRAL, /* Nm */
    PE_DIAG_TORQUE_HOLD, /* Nm */
    PE_DIAG_TORQUE_READ, /* Nm */
    PE_DIAG_TORQUE_EST, /* Nm */
    PE_DIAG_SCALE_ABC, /* 1 */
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
    PE_DIAG_U_PI_PRE_SAT_MD, /* V */
    PE_DIAG_U_PI_PRE_SAT_MQ, /* V */
    PE_DIAG_U_PI_PRE_SAT_DD, /* V */
    PE_DIAG_U_PI_PRE_SAT_DQ, /* V */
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
    PE_DIAG_THETA_MECH, /* rad */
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
    PE_DIAG_SCALE_UVW, /* 1 */
    PE_DIAG_COUNT
} Enum_Diag_Index;

typedef enum {
    PE_EVT_INSTANCE,
    PE_EVT_EVENT,
    PE_EVT_SAMPLE,
    PE_EVT_VERSION,
    PE_EVT_MODE,
    PE_EVT_FAULTS,
    PE_EVT_SPEED_DUE,
    PE_EVT_SPEED_CALLED,
    PE_EVT_SPEED_CTRL_VALID,
    PE_EVT_SPEED_UPDATED,
    PE_EVT_TORQUE_ORIGIN,
    PE_EVT_CUR_CMD_VALID,
    PE_EVT_CUR_CMD_EVENT,
    PE_EVT_CUR_LOOP_CALLED,
    PE_EVT_CUR_INT_COMMIT,
    PE_EVT_CUR_PI_LIMIT_MASK,
    PE_EVT_MOD_LIMIT_MASK,
    PE_EVT_PWM_REQ_VALID,
    PE_EVT_LOAD_ID,
    PE_EVT_ASW_CALLS,
    PE_EVT_SAMPLE_US,
    PE_EVT_POSITION_US,
    PE_EVT_LOAD_US,
    PE_EVT_CENTER_US,
    PE_EVT_EXIT_TRIP_PHASE_MASK,
    PE_EVT_SPEED_FBK_READY,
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
    PE_EVT_PHASE_CURRENT_VALID_MASK,
    PE_EVT_BUS_VOLTAGE_VALID_MASK,
    PE_EVT_IDC_VALID_MASK,
    PE_EVT_ZERO_COUNT,
    PE_EVT_ZERO_READY,
    PE_EVT_ZERO_REASON,
    PE_EVT_ZERO_BAD_CH_MASK,
    PE_EVT_OFFSETS_USED,
    PE_EVT_SELF_TEST,
    PE_EVT_DRIVE_ENABLE,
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
    PE_EVT_BUS_LATCHED,
    PE_EVT_COUNT
} Enum_Evt_Index;

/* 注入事件与调用前的 Entries 比较，从 0 开始，-1 禁用。出口跳闸适用于两种路径。 */
typedef struct {
    bool is_Spd_Mode, is_Board_Timing; /* 选择速度给定（否则为转矩）及板端采样与装载时序。 */
    double Exit_Trip_At; /* 在控制交接后的出口复核注入 A 相跳闸。 */
    bool is_Raw_IO; /* 合成板级原码，要求板端时序且无停机改阻请求。 */
    /* 仅原码路径使用，依次为缺失 ADC、旋变超时、旋变故障和校零异常的事件号。 */
    double ADC_Miss_At, RDC_Timeout_At, RDC_Flt_At, Bad_Zero_At;
} Struct_ISR_Opt;

/**
 * @brief 在主机原码路径的首个事件前选择 ADC 零码与倍率。
 *
 * @param[in,out]  Target  本实例的板级采集、通信与控制上下文
 * @param[in]      Opt     手动零码开关、手动倍率开关、零码和倍率
 *
 * @retval true   启动设置有效并已生效。
 * @retval false  选项不合法、启动时机不符或重配被拒绝。
 *
 * @pre Target 已初始化，尚未接收 PWM 事件。
 */
bool PC_ADC_Init(Struct_F28335_Target *Target, const double Opt[4]);

/**
 * @brief 执行一次主机虚拟 PWM 中断并导出本拍结果。
 *
 * @param[in,out]  Target   本实例的板级采集、通信与控制上下文
 * @param[in]      Opt      主机时序、命令模式与故障注入选项
 * @param[in]      Samples  按回放端口顺序排列的 14 列输入
 * @param[out]     Ctrl     按回放端口顺序排列的 19 列控制结果
 * @param[out]     Diag     浮点观测数组，仅与 Evt 均非空时写出
 * @param[out]     Evt      整数事件数组，仅与 Diag 均非空时写出
 *
 * @retval true   已导出本拍结果，业务状态由结果列给出。
 * @retval false  输入、实例状态或调度结果不支持导出。
 *
 * @pre 实例已初始化且空闲。原码路径使用板级时序，不同时处理回放改阻请求。
 * @post 仅当 Diag 和 Evt 同时提供时写入观测。返回 false 时丢弃本次输出，实例可能已推进。
 * @note 原码路径前六列为比较值除以周期计数，工程量路径前六列为逻辑请求占空比。
 */
bool PC_PWM_ISR(Struct_F28335_Target *Target, const Struct_ISR_Opt *Opt,
                const double Samples[PE_REPLAY_INPUTS], double Ctrl[PE_REPLAY_OUTPUTS],
                float Diag[PE_DIAG_COUNT], uint32_t Evt[PE_EVT_COUNT]);
#endif
