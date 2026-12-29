/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file Drive_Ctrl_Internal.h
 * @brief 整机调度、电机控制和条件编译测试共用的内部接口。
 */

#ifndef DRIVE_CTRL_INTERNAL_H
#define DRIVE_CTRL_INTERNAL_H

#include "Drive_Ctrl.h"

/**
 * @brief 以当拍误差迁移实际已提交积分，全部候选有限后才写入控制状态。
 *
 * @param[in,out] Ctrl        本拍正常提交后的积分状态，只有控制出口可写
 * @param[in]     Out         本拍控制结果，速度反馈为拍初值
 * @param[in]     Delta_Kp    电流比例增益差，V/A，未调整轴为零
 * @param[in]     Delta_Spd   速度比例增益差，N·m/(r/min)，未调整为零
 * @return 迁移成功为真，失败不改变任何轴。
 * @pre 调度已排除限幅、退运与故障。涉及速度时必须处于速度实调拍。
 */
bool PI_State_Migrate(Struct_Mtr_Ctrl_State *Ctrl, const Struct_Drive_Out *Out,
                      const Struct_Axes *Delta_Kp, float Delta_Spd);

#if PE_UNIT_TEST
typedef struct { uint32_t Inst, Evt; bool is_Start, is_Rst; } Struct_UT_Cmd_Edge;
extern Struct_UT_Cmd_Edge UT_Cmd_Edge;

/**
 * @brief 在单元测试中独立推进一次反馈诊断。
 *
 * 仅用于独立测试实例。Out->Flt 为合并锁存前的本拍故障。
 *
 * @param[in,out]  State  本实例的整机运行与故障状态
 * @param[in]      Param  已构建的整机参数组
 * @param[in]      In     本拍整机输入快照
 * @param[out]     Out    只写入本拍运动反馈和锁存前故障位
 *
 * @return 本拍反馈满足恢复条件时为 true。
 */
bool UT_Drive_Ctrl_Fbk_Step(Struct_Drive_State *State, const Struct_Drive_Param *Param,
                            const Struct_Drive_In *In, Struct_Drive_Out *Out);
#endif

/**
 * @brief 清零新实例并绑定电机与参数版本，初态置为休眠。
 *
 * 仅限已构建的控制组、非零实例和独占状态区。
 *
 * @param[out]  State  本实例的整机运行与故障状态
 * @param[in]   Inst   非零驱动实例号
 * @param[in]   Param  已构建的整机参数组
 */
void Drive_State_Init(Struct_Drive_State *State, uint32_t Inst, const Struct_Drive_Param *Param);

/**
 * @brief 锁存整机故障并在首次进入故障态时复位电机控制。
 *
 * @param[in,out]  State  本实例的整机运行与故障状态
 * @param[in]      Cause  待锁存的故障位掩码
 * @param[in]      Evt    本拍控制事件号
 * @param[in]      Now    当前时刻，μs
 *
 * @pre ASW 或 RTE 已判定有当前故障或已有锁存。
 * @post 追加故障位但保留首次原因与事件号，不重建整个驱动实例。
 */
void Drive_Flt_Latch(Struct_Drive_State *State, uint32_t Cause, uint32_t Evt, uint32_t Now);

/* 供 RTE 准入或 Drive_Ctrl_Step 完成入口校验后使用。准入后到交付结束禁止改写本拍快照及活动参数。 */
typedef enum {
    PE_PATH_ACTIVE,   /* 本地原码，复用采集端构建的身份和时标，仍检查版本及样本历史 */
    PE_PATH_FRAME,    /* RTE 准入外部快照，应用层仍核对命令时效和两桥独立时标 */
    PE_PATH_UNIT      /* 独立入口在本层完成所需配对或校验，不能假定经过 RTE */
} Enum_Mtr_Path;

/**
 * @brief 对已准入快照执行反馈诊断、模式转换、电机控制与故障收尾。
 *
 * @param[in,out]  State       本实例的整机运行与故障状态
 * @param[in]      Param       已构建的整机参数组
 * @param[in]      In          本拍整机输入快照
 * @param[in]      is_Spd_Due  本拍是否到达速度调节时刻
 * @param[in,out]  Out         入口故障及本拍控制结果、执行请求与故障记录
 * @param[in]      e_Path      本地采集、外部快照或独立单元的调用来源
 *
 * @retval PE_OK  已完成本拍控制，业务故障见 Out->Flt。
 *
 * @pre 入口已核对实例与活动参数，Out 携带本拍入口故障，调用期间不允许切换快照。
 * @note 速度调节读取拍初反馈，故障收尾在电机计算之后执行。
 */
Enum_Status Drive_Ctrl_Active_Step(Struct_Drive_State *State, const Struct_Drive_Param *Param,
                                   const Struct_Drive_In *In, bool is_Spd_Due, Struct_Drive_Out *Out,
                                   Enum_Mtr_Path e_Path);

/**
 * @brief 整体清零运行组的速度、电流和给定发布状态。
 *
 * @param[out]  State  本次运行的速度、电流和给定状态
 */
void Mtr_Ctrl_Rst(Struct_Mtr_Ctrl_State *State);

/**
 * @brief 按调用来源协调速度环、电流环与自举交接。
 *
 * @param[in,out]  State              本实例的整机运行与故障状态
 * @param[in]      Param              已构建的整机参数组
 * @param[in]      In                 本拍整机输入快照
 * @param[in]      is_Spd_Due         本拍是否到达速度调节时刻
 * @param[in]      Old_Spd            拍初速度反馈，r/min
 * @param[in]      is_Boot_Run_Entry  本拍是否刚从自举进入运行
 * @param[in,out]  Out                本拍模式、控制结果、执行请求与故障记录
 * @param[in]      e_Path             本地采集、外部快照或独立单元的调用来源
 *
 * @pre 整机路径已处理命令，独立路径由调用方提供速度斜坡初值。
 * @post 速度任务到期却更新失败时撤销旧转矩资格。退出运行组的复位由对应入口负责。
 */
void Mtr_Ctrl_Path_Step(Struct_Drive_State *State, const Struct_Drive_Param *Param,
                        const Struct_Drive_In *In, bool is_Spd_Due, float Old_Spd, bool is_Boot_Run_Entry, Struct_Drive_Out *Out,
                        Enum_Mtr_Path e_Path);

#if PE_INTEGRATION_TEST
/* PC 单线程逐拍读取，先匹配实例、事件，逆变换成功后才读取本拍数据。 */
typedef struct {
    uint32_t Inst, Evt;
    float Theta_Sample, Theta_Center;
    bool is_Transformed, is_Same_Sample, is_Same_Center;
    Struct_Phs Volt_Phs_Cmd;
} Struct_Cur_Trace;
extern Struct_Cur_Trace IT_Cur;
#endif
#endif
