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
    uint32_t instance, event, origin, version;
    bool valid;
} PeCurrentCommand;
typedef struct {
    PeAxes integral;
    bool previous, unresolved;
} PeCurrentState;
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
} PeDrive;
typedef struct {
    PeActuation request;
    PeDriveMode mode;
    PeCurrentCommand command;
    PeMotion motion;
    PeAxes feedback, old;
    PeRegulation control;
    PeModulation modulation;
    uint32_t faults;
    bool speed_called, loop_called, waiting, limited, unresolved;
} PeDriveOutput;

/* 单写者。指针非空，输入、状态与输出区不重叠。时间戳同一微秒时基。
 * 仅在零初始化或已获准的完整重建时调用 Init。正常复位通过 Exec。 */
PeStatus CtrlSw_Init(PeDrive *state, uint32_t instance, const PeDriveParam *p);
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

#endif
