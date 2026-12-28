/* SPDX-License-Identifier: Apache-2.0 */
#ifndef MOTION_FBK_H
#define MOTION_FBK_H

#include "Product_Cfg.h"

typedef struct {
    bool is_Pos_Seen; /* 已有真实前样，供单拍诊断使用 */
    uint16_t Index; /* 最近一次有效位置 */
    uint32_t Time;
    float Theta_Mech[PE_MOTION_WINDOW]; /* 机械角 rad，冷建及失样后从零开始 */
    float Spd_Prot, Spd_Ctrl_Fil_1; /* 超速检测、控制第一级，r/min */
    Struct_Fil Spd_Ctrl_Fil_2; /* 控制第二级，r/min */
} Struct_Motion_State;
/* 电角 rad、机械转速 r/min、电角速度 rad/s。速度就绪与位置首样分开。 */
typedef struct { float Theta_Elec, Spd, Omega_Elec; bool is_Spd_Ready; } Struct_Motion;

/* 每个实例独占一份零初始化的状态。指针非空，输入、状态与输出不重叠。
 * Theta_Mech 为机械角（rad），Time 为位置锁存时刻（μs）。
 * 首样输出电角并建立位置历史，下一连续样本才标记速度就绪。
 * 失败时不改写 State 和 Out。 */
bool Motion_Fbk_Step(Struct_Motion_State *State, const Struct_Drive_Param *Param, float Theta_Mech,
                     uint32_t Time, Struct_Motion *Out);

#endif
