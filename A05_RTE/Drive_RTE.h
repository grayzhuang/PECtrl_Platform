/* SPDX-License-Identifier: Apache-2.0 */
#ifndef DRIVE_RTE_H
#define DRIVE_RTE_H

#include "Drive_Ctrl.h"
#include "BSW_Service.h"

typedef enum { PE_EDIT, PE_DEFAULTS, PE_DISCARD, PE_APPLY, PE_SAVE, PE_SPEED_RATE } Enum_Param_Calib_Action;
typedef enum { PE_IDLE, PE_READY, PE_APPLIED, PE_DENIED, PE_UNSUPPORTED, PE_QUEUED } Enum_Param_Calib_Status;
typedef struct {
    uint32_t Inst, ID, Base;
    bool is_Authorized;
    Enum_Param_Calib_Action e_Action;
    float Rs;
    Struct_Axes Kp;
    float Spd_Rate; /* PE_SPEED_RATE 只允许收紧转速给定斜率，(r/min)/s */
} Struct_Param_Calib;
typedef struct {
    uint32_t ID, Base, Applied_Evt;
    volatile Enum_Param_Calib_Status e_Status;
    Struct_Param_Calib Req; /* 从入队至回执不可改写 */
    Struct_Drive_Param Pending;
} Struct_Param_Calib_State;
typedef struct {
    uint32_t Load_ID, Clk;
    uint16_t PWM_Available_Mask; /* 低六位声明已配置的通道 */
    uint32_t Flt;          /* 入口已有的板级或采集错误 */
} Struct_Window_State;
typedef struct {
    Struct_Drive_Param Active; /* 由初始化、独占换机或拍首采用整组发布，其余路径只读 */
    Struct_Param_Calib_State Param_Calib;
    Struct_Drive_State Drive;
    Struct_PWM PWM;
    uint32_t Start_Time, Clk, Evt, Sample, Calls;
    uint16_t Cnt;
    bool is_Init, is_Acquired, is_Spd_Due; /* is_Acquired 后 Evt 与 Sample 才有历史值 */
} Struct_Drive_RTE;

/* 时标和间隔以 μs 计。同步交接。输入和交付对象不重叠。每次调用对应一个外部事件。
 * PE_OK 仅表示完成调用。PWM.is_Inhibit_Cmd 为本拍命令，物理输出取决于板级保护。 */
Enum_Status Drive_RTE_Init(Struct_Drive_RTE *RTE, const Struct_Drive_Cfg *Cfg, uint32_t Inst,
                           uint32_t Now, uint32_t Clk);
/* 整拍借用调用方的只读快照。返回前 In、Window 不得被其他写者改动。
 * 切版和撤销复位授权只作用于本拍的内部视图，不回写 In。 */
Enum_Status Drive_RTE_Step(Struct_Drive_RTE *RTE, const Struct_Drive_In *In,
                           const Struct_Window_State *Window, Struct_Drive_Out *Out);
/* 分阶段调度与 Drive_RTE_Step 二选一。仅 Drive_RTE_Begin 返回 PE_OK 后，用同一事件、窗口和
 * Prepared 依次执行 ASW 和一次 Drive_RTE_Finish。Prepared 与 In 分离，仅成功时写入。
 * Drive_RTE_Begin 独立初始化 Out，中途不允许其他写者或跨拍保存。 */
Enum_Status Drive_RTE_Begin(Struct_Drive_RTE *RTE, const Struct_Drive_In *In,
                            const Struct_Window_State *Window, Struct_Drive_Out *Out,
                            Struct_Drive_In *Prepared);
Enum_Status Drive_RTE_Finish(Struct_Drive_RTE *RTE, const Struct_Drive_In *Prepared,
                             const Struct_Window_State *Window, Struct_Drive_Out *Out,
                             Enum_Status e_Status);
/* 当拍故障撤权。首次进入故障态复位调节器，保留已生成的请求和计算记录。 */
void Drive_RTE_Inhibit(Struct_Drive_RTE *RTE, Struct_Drive_Out *Out, uint32_t Cause, uint32_t Evt);
/* 同一后台写者。Param_Calib_Req 冻结单个请求，Param_Calib_Idle_Step 准备整组，只有 ISR 能采用 READY。
 * 无并发调度时可在两拍间直接调用 Param_Calib_Step 完成入队和准备。
 * 活动版、已就绪的候选和相应资格只读。换机还需独占、停机并确认输出禁止。 */
Enum_Param_Calib_Status Param_Calib_Req(Struct_Drive_RTE *RTE, Struct_Param_Calib Param_Calib);
/* 仅由同一后台写者在请求已为 PE_QUEUED 时调用。轮询直接读取 cal.status。 */
Enum_Param_Calib_Status Param_Calib_Idle_Step(Struct_Drive_RTE *RTE);
Enum_Param_Calib_Status Param_Calib_Step(Struct_Drive_RTE *RTE, Struct_Param_Calib Param_Calib);
Enum_Status Mtr_Select(Struct_Drive_RTE *RTE, Enum_Mtr_ID e_Mtr, uint32_t Now, bool is_Disabled,
                       bool is_PWM_Inhibited);
#endif
