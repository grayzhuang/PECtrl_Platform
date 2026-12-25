/* SPDX-License-Identifier: Apache-2.0 */
#ifndef PE_DRIVE_RTE_H
#define PE_DRIVE_RTE_H

#include "pe_drive.h"
#include "pe_services.h"

typedef enum { PE_EDIT, PE_DEFAULTS, PE_DISCARD, PE_APPLY, PE_SAVE } PeCalAction;
typedef enum { PE_IDLE, PE_READY, PE_APPLIED, PE_DENIED, PE_UNSUPPORTED } PeCalStatus;
typedef struct {
    uint32_t instance, id, base;
    bool authorized;
    PeCalAction action;
    float resistance;
    PeAxes kp;
} PeCalibration;
typedef struct {
    uint32_t id, base, applied_event;
    PeCalStatus status;
    PeDriveParam pending;
} PeCalState;
/* 同步写入六个内部影子寄存器。返回故障字，写入位和物理输出许可相互独立。 */
typedef uint32_t (*PeShadowWrite)(const uint16_t compare[6], uint16_t *written);
typedef struct {
    uint32_t load_id, clock;
    uint16_t available_mask; /* 低六位表示可写相 */
    bool late, late_after_abc; /* 主机故障注入，不模拟硬件保护 */
    PeShadowWrite write;      /* 空指针用主机交接，目标无驱动时还须关闭可写掩码 */
    uint32_t faults;          /* 入口已有的时基或板级错误 */
} PeWindowState;
typedef struct {
    PeDriveParam active;
    PeCalState cal;
    PeDrive drive;
    PePwm pwm;
    uint32_t start_us, clock, event, sample, now_us, calls, submissions;
    uint16_t counter;
    bool initialized, seen_event, acquired, speed_due;
} PeDriveRte;

/* 同步交接。输入和交付对象不重叠。每次调用对应一个外部事件。
 * 返回 PE_OK 仍需查 request、faults 及 pwm.accepted。禁止请求不等同物理关断。 */
PeStatus pe_drive_init(PeDriveRte *rte, const PeDriveConfig *config,
                       uint32_t instance, uint32_t now_us, uint32_t clock);
PeStatus pe_rte_fast_step(PeDriveRte *rte, const PeDriveInput *input,
                          const PeWindowState *window, PeDriveOutput *out);
/* 分阶段调度与 fast_step 二选一。仅 begin 返回 PE_OK 后，用同一事件、窗口和
 * prepared 依次执行 ASW 和一次 finish。中途不允许其他写者或跨拍保存。 */
PeStatus pe_rte_begin(PeDriveRte *rte, const PeDriveInput *input, const PeWindowState *window,
                      PeDriveOutput *out, PeDriveInput *prepared);
PeStatus pe_rte_finish(PeDriveRte *rte, const PeDriveInput *prepared, const PeWindowState *window,
                       PeDriveOutput *out, PeStatus status);
/* ISR 结束前复核故障，不重跑控制，不擦除已写位。 */
void pe_rte_inhibit(PeDriveRte *rte, PeDriveOutput *out, uint32_t cause, uint32_t event);
/* 由同一线程在两次入口之间调用。停机重选还需外部确认已禁用和禁止。 */
PeCalStatus pe_calibrate(PeDriveRte *rte, PeCalibration request);
PeStatus pe_motor_select(PeDriveRte *rte, MtrId_t motor, uint32_t now_us,
                         bool disabled, bool inhibited);
#endif
