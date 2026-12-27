/* SPDX-License-Identifier: Apache-2.0 */
#ifndef DRIVE_CTRL_H
#define DRIVE_CTRL_H

#include "Product_Cfg.h"
#include "Drive_IO.h"
#include "Flt_Diag.h"

typedef struct {
    bool started;
    uint32_t time_us;
    float angle;
    PeFilter rpm;
} PeMotionState;
typedef struct { float angle, rpm, omega; bool ready; } PeMotion;
typedef struct { float sample[2], center[2]; } PeAngles;
typedef struct {
    uint16_t owner;
    uint32_t sequence;
    bool seen, low_enable, low_reset;
    PeDriveCommand command;
} PeEdges;
typedef struct {
    uint32_t id, start_us, exit_us;
    bool charging, exiting, cancelled;
} PeBootstrap;
typedef struct {
    float ramp, integral, torque, torque_ramp;
    uint32_t event, time_us;
    bool valid, limited;
} PeSpeed;
typedef struct {
    PePoint point;
    float torque_read; /* TrqCmd 读到的请求，限幅与斜坡之前，N·m */
    uint32_t instance, event, origin, version;
    bool valid;
} PeCurrentCommand;
typedef struct {
    PeAxes integral;
    bool previous;
} PeCurrentState;
/* 只含随运行结束整体归零的状态。速度斜坡在下一次获准的速度拍取反馈。 */
typedef struct {
    PeSpeed speed;
    PeCurrentState current;
    bool published;
} PeMotorCtrlState;
/* 单写者发布。实例、电机、配置版与派生版必须同时匹配。 */
typedef struct {
    uint32_t instance, version;
    MtrId_t motor;
    bool valid;
} PeParamPermit;

/* 故障字 b3～b6，按母线及方向保留来源。整机故障类别见 PE_F_UNDER、PE_F_OVER。 */
enum {
    PE_BUS_ABC_UNDER = 1U << 3, PE_BUS_ABC_OVER = 1U << 4,
    PE_BUS_UVW_UNDER = 1U << 5, PE_BUS_UVW_OVER = 1U << 6
};
typedef struct {
    PeConfirm under, over;
    uint32_t first_under_event, first_over_event; /* 本轮首次确认的控制事件号 */
} PeBusFault;

typedef struct {
    uint32_t instance, entered_us, latched, first_cause, first_event;
    PeDriveMode mode;
    PeSource source;
    uint16_t owner, bad_phase, over_phase, trip_bridge;
    PeEdges edges;
    PeBootstrap boot;
    PeMotionState motion;
    PeConfirm phase[6];
    PeBusFault bus[2]; /* ABC、UVW 分别计时 */
    uint16_t bus_latched; /* 已确认且尚未授权清除的来源位 */
    PeMotorCtrlState control;
    PeParamPermit param;
    uint32_t adc_version; /* 原始采集时由产品层在首帧前绑定，工程量入口为零 */
    uint32_t adc_sample;
    bool adc_seen;
} PeDrive;
typedef struct {
    PeActuation request;
    PeDriveMode mode;
    PeCurrentCommand command;
    PeMotion motion;
    PeAxes feedback, old;
    PeRegulation control;
    PeModulation modulation;
    float speed_feedback; /* 速度环实调时使用的拍初反馈，r/min */
    uint32_t faults;
    bool speed_called, loop_called, waiting, limited;
} PeDriveOutput;

/* 单写者。指针非空，输入、状态与输出区不重叠。时间戳同一微秒时基。
 * 仅在零初始化或已获准的完整重建时调用 Init。正常复位通过 Exec。 */
PeStatus CtrlSw_Init(PeDrive *state, uint32_t instance, const PeDriveParam *p);
bool CtrlSw_ParamValid(const PeDrive *state, const PeDriveParam *p);
bool CtrlSw_AdcMatches(const PeDrive *state, const PeDriveInput *in);
PeStatus CtrlSw_Exec(PeDrive *state, const PeDriveParam *p, const PeDriveInput *in,
                     bool speed_due, PeDriveOutput *out);
bool MotionFbk_Upd(PeMotionState *state, const PeDriveParam *p, float mechanical,
                   uint32_t time_us, PeMotion *out);
bool PhaseAngle_Calc(const PeDriveParam *p, const PeTiming *t, PeMotion motion, PeAngles *out);
bool SpdCtrl_Exec(PeSpeed *speed, const PeDriveParam *p, const PeDriveInput *in,
                  PeRange limits, float old_rpm);
bool TrqCmd_Exec(PeSpeed *speed, const PeDriveParam *p, PeRange limits,
                 float request, float *torque);
bool CurCmdGen_Exec(const PeDriveParam *p, const PeDriveInput *in, PeMotion motion,
                    PeSpeed *speed, PeCurrentCommand *out);
void MtrCtrl_Exec(PeDrive *state, const PeDriveParam *p, const PeDriveInput *in,
                  bool speed_due, float old_rpm, PeDriveOutput *out);

/* 独立反馈诊断。整拍调用 CtrlSw_Exec，不重复执行各控制阶段。 */
bool CtrlSw_Check(PeDrive *s, const PeDriveParam *p, const PeDriveInput *in, PeDriveOutput *out);
/* 独立给定使用本拍运动和诊断结果。提交与收尾仅消费同一次计算的结果。 */
void MtrCtrl_Command(PeDrive *s, const PeDriveParam *p, const PeDriveInput *in,
                     PeGate gate, PeDriveOutput *out);
void CurCtrl_Commit(PeCurrentState *s, const PeDriveInput *in, PeGate gate, PeDriveOutput *out);
void MtrCtrl_Finish(PeDrive *s, PeGate gate, PeDriveOutput *out);
void CtrlSw_Latch(PeDrive *s, const PeDriveInput *in, PeDriveOutput *out);

#endif
