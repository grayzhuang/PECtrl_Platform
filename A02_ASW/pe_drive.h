/* SPDX-License-Identifier: Apache-2.0 */
#ifndef PE_DRIVE_H
#define PE_DRIVE_H

#include "ProductConfig.h"
#include "pe_drive_io.h"
#include "pe_fault.h"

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
    bool previous, unresolved;
} PeCurrentState;
/* 单写者发布。实例、电机、配置版与派生版必须同时匹配。 */
typedef struct {
    uint32_t instance, version;
    MtrId_t motor;
    bool valid;
} PeParamPermit;
typedef struct {
    uint32_t instance, entered_us, latched, first_cause, first_event;
    PeDriveMode mode;
    PeSource source;
    uint16_t owner, bad_phase, over_phase, trip_bridge;
    PeEdges edges;
    PeBootstrap boot;
    PeMotionState motion;
    PeConfirm phase[6];
    PeSpeed speed;
    PeCurrentState current;
    bool published;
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
    bool speed_called, loop_called, waiting, limited, unresolved;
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
/* 单元回放先提供本拍完整的诊断结果，整机入口在调用前完成判据。 */
void CurCtrl_Exec(PeCurrentState *state, const PeDriveParam *p, const PeDriveInput *in,
                  PeGate gate, PeDriveOutput *out);

/* 分阶段装配使用整机入口相同的判据。参数已初始化、输入已通过 RTE 入口检查，
 * out 从零开始。以下各阶段在同一拍内按序调用，不能与整机入口重复执行。 */
bool CtrlSw_Check(PeDrive *s, const PeDriveParam *p, const PeDriveInput *in, PeDriveOutput *out);
void CtrlSw_State(PeDrive *s, const PeDriveParam *p, const PeDriveInput *in,
                  bool healthy, PeDriveOutput *out);
PeGate MtrCtrl_Speed(PeDrive *s, const PeDriveParam *p, const PeDriveInput *in,
                     bool speed_due, float old_rpm, PeDriveOutput *out);
void MtrCtrl_Command(PeDrive *s, const PeDriveParam *p, const PeDriveInput *in,
                     PeGate gate, PeDriveOutput *out);
/* 返回 true 时执行角度预测与电流变换，且 previous && !waiting 时调节。
 * 任何阶段失败均须设置 faults，仍然执行提交阶段以清除失效状态。 */
bool CurCtrl_Begin(const PeCurrentState *s, const PeDriveParam *p, const PeDriveInput *in,
                   PeGate gate, PeDriveOutput *out);
void CurCtrl_Commit(PeCurrentState *s, const PeDriveInput *in, PeGate gate, PeDriveOutput *out);
void MtrCtrl_Finish(PeDrive *s, PeGate gate, PeDriveOutput *out);
void CtrlSw_Latch(PeDrive *s, const PeDriveInput *in, PeDriveOutput *out);

#endif
