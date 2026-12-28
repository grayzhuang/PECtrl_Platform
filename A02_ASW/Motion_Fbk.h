/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file Motion_Fbk.h
 * @brief 机械角采样、位置连续性检查与控制及保护转速估计接口。
 */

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

/**
 * @brief 由连续机械角样本估算控制转速、保护转速和电角。
 *
 * 首样仅建立位置历史，下一连续样本才给出速度资格。保护取相邻位置差，控制使用滑窗和两级滤波。
 *
 * @param[in,out]  State       本实例的位置历史和速度滤波状态
 * @param[in]      Param       已构建的整机参数组
 * @param[in]      Theta_Mech  一周内的机械角，rad
 * @param[in]      Time        采样时刻，μs
 * @param[out]     Out         本拍电角、速度和就绪标志
 *
 * @retval true   已接收位置，速度资格另查 is_Spd_Ready。
 * @retval false  角度、采样间隔或位置步进不合格。
 *
 * @pre 每个实例独占零初始化的状态，指针非空，输入、状态与输出互不重叠。
 * @post 失败时保留原状态和输出。机械转速以 r/min 计，电角速度以 rad/s 计。
 */
bool Motion_Fbk_Step(Struct_Motion_State *State, const Struct_Drive_Param *Param, float Theta_Mech,
                     uint32_t Time, Struct_Motion *Out);

#endif
