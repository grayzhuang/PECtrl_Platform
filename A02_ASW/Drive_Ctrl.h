/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file Drive_Ctrl.h
 * @brief 双三相整机反馈诊断、命令判定、运行状态转换与故障锁存接口。
 */

#ifndef DRIVE_CTRL_H
#define DRIVE_CTRL_H

#include "Motion_Fbk.h"
#include "Drive_IO.h"
#include "Common/Diagnostic/Flt_Diag.h"

/* 电角单位为 rad。独立预测按 ABC、UVW 排列，本地共用旋转时只读下标 0。 */
typedef struct { float Theta_Sample[2], Theta_Center[2]; } Struct_Phs_Ang;
typedef struct {
    uint16_t Owner;
    uint32_t Sequence;
    bool is_Seen, is_Low_Enb, is_Low_Rst; /* 同一命令所有者先出现低电平，后续新命令才可形成对应上升沿。 */
    Struct_Drive_Cmd Drive_Cmd; /* 外部帧同序号重送时校对载荷，板端由采集路径识别新命令。 */
} Struct_Drive_Cmd_Edge;
typedef struct {
    float Spd_Ramp, Integral, Trq_Cmd, Trq_Ramp; /* 速度斜坡为 r/min，PI 积分、保持转矩和转矩斜坡为 N·m。 */
    uint32_t Evt, Time; /* 最近一次成功更新速度环的事件号与时间戳（μs），跨分频间隔保持。 */
    bool is_Valid, is_Limited;
} Struct_Spd_State;
typedef struct {
    Struct_Cur_Point Point;
    float Trq_Read; /* 转矩或速度模式下限幅与斜坡前的转矩请求，N·m */
    uint32_t Inst, Evt, Origin, Ver; /* Evt 为给定发布拍。速度模式的 Origin 为转矩来源拍，其余模式等于 Evt。 */
    bool is_Valid;
} Struct_Cur_Cmd;
typedef struct {
    Struct_Axes Integral; /* 共差模四轴已提交的积分电压，V。 */
    bool is_Fbk_Pre_Valid; /* 前拍已取得反馈资格，首个合格拍可尚未执行 PI */
} Struct_Cur_Ctrl_State;
/* 只含随运行结束整体归零的状态。速度斜坡在下一次获准的速度拍取反馈。 */
typedef struct {
    Struct_Spd_State Spd;
    Struct_Cur_Ctrl_State Cur;
    bool is_Cur_Cmd_Published; /* 本轮运行已发布过电流给定，本拍有效性看 Cur_Cmd.is_Valid */
} Struct_Mtr_Ctrl_State;
/* 单写者发布。实例、电机、配置版与派生版必须同时匹配。 */
typedef struct {
    uint32_t Inst, Ver;
    Enum_Mtr_ID e_Mtr;
    bool is_Valid;
} Struct_Param_Permit;

/* 故障字 b3～b6，按母线及方向保留来源。整机故障类别见 PE_F_UNDER、PE_F_OVER。 */
enum {
    PE_BUS_ABC_UNDER = 1U << 3, PE_BUS_ABC_OVER = 1U << 4,
    PE_BUS_UVW_UNDER = 1U << 5, PE_BUS_UVW_OVER = 1U << 6
};
typedef struct {
    Struct_Flt_Confirm Under, Over;
    uint32_t First_Under_Evt, First_Over_Evt; /* 本轮首次确认的控制事件号 */
} Struct_Bus_Flt;

typedef struct {
    /* Entered_Time 为模式进入时刻（μs）。普通复位清锁存，保留首因及其事件号。 */
    uint32_t Inst, Entered_Time, Flt_Latched, First_Cause, First_Evt;
    bool is_Boot_Run_Pending; /* 自举转 Run 后仍可在正常首令等待时交付 50% */
    Enum_Drive_Mode e_Mode;
    Enum_Drive_Cmd_Src e_Src;
    /* 异常相与过流相按 ABCUVW 排位，跳闸桥按 ABC、UVW 排位。 */
    uint16_t Owner, Bad_Phs_Mask, Over_Phs_Mask, Trip_Bridge_Mask;
    Struct_Drive_Cmd_Edge Drive_Cmd_Edge;
    Struct_Motion_State Motion;
    Struct_Flt_Confirm Cur_Phs_Flt[6];
    Struct_Bus_Flt Bus[2]; /* ABC、UVW 分别计时 */
    uint16_t Bus_Latched; /* 已确认且尚未授权清除的来源位 */
    Struct_Mtr_Ctrl_State Ctrl;
    Struct_Param_Permit Param;
    uint32_t ADC_Ver; /* 原始采集时由产品层在首帧前绑定，工程量入口为零 */
    uint32_t ADC_Sample;
    bool is_ADC_Seen;
} Struct_Drive_State;
typedef struct {
    Struct_Actuation Gate_Req; /* 本拍软件请求，须结合出口撤权与硬件禁止判断实际输出。 */
    Enum_Drive_Mode e_Mode;
    Struct_Cur_Cmd Cur_Cmd;
    Struct_Motion Motion;
    Struct_Axes Cur_Fbk, Cur_Integral_Old; /* 本拍电流反馈（A）和计算前的积分电压（V）。 */
    Struct_Cur_Reg Cur_Reg;
    Struct_Mod PWM_Mod;
    float Spd_Fbk; /* 速度环实调时使用的拍初反馈，r/min */
    uint32_t Flt;
    bool is_Spd_Ctrl_Called, is_Cur_Ctrl_Called;
    bool is_Spd_PI_Limited; /* 仅实调拍有效，表示零限矩或 PI 输出裁剪，不含给定斜坡。 */
    bool is_Waiting; /* 等待启动准入或首个有效的速度环输出 */
    bool is_Ctrl_Limited; /* 汇总速度环、给定降额或撤注入、电流 PI 和调制跨度限制 */
} Struct_Drive_Out;

/**
 * @brief 将整机控制状态绑定到实例与已构建的参数组。
 *
 * @param[out]  State  待初始化的整机运行与故障状态
 * @param[in]   Inst   非零驱动实例号
 * @param[in]   Param  已构建的整机参数组
 *
 * @retval PE_OK       已建立初始状态和参数绑定。
 * @retval PE_INVALID  存储区、实例号或参数版本无效。
 *
 * @pre 单写者独占零初始化或获准完整重建的状态区，状态与参数不重叠。
 * @note 正常故障复位由控制拍处理，不重新初始化实例。
 * @see Drive_Ctrl_Step
 */
Enum_Status Drive_Ctrl_Init(Struct_Drive_State *State, uint32_t Inst, const Struct_Drive_Param *Param);

/**
 * @brief 核对实例、电机、配置版和派生版是否与当前许可一致。
 *
 * @param[in]  State  当前实例保存的参数许可
 * @param[in]  Param  已构建的整机参数组
 *
 * @return 许可有效且各项匹配时为 true。
 */
bool Drive_Ctrl_Param_Matches(const Struct_Drive_State *State, const Struct_Drive_Param *Param);

/**
 * @brief 判断 ADC 质量证据能否用于当前帧。
 *
 * @param[in]  State  本实例的整机运行与故障状态
 * @param[in]  In     本拍整机输入快照
 *
 * @return 原码证据匹配，或实例和输入均使用零版本的工程量约定时为 true。
 *
 * @pre State 和 In 指针有效。
 * @note 原码路径要求版本、实例、事件、样本和两桥采样时标匹配，且样本未被消费。
 */
bool Drive_Ctrl_ADC_Matches(const Struct_Drive_State *State, const Struct_Drive_In *In);

/**
 * @brief 根据本拍快照执行一次独立整机控制。
 *
 * @param[in,out]  State       本实例的整机运行与故障状态
 * @param[in]      Param       已构建的整机参数组
 * @param[in]      In          本拍整机输入快照
 * @param[in]      is_Spd_Due  本拍是否到达速度调节时刻
 * @param[out]     Out         本拍模式、控制结果、执行请求与故障记录
 *
 * @retval PE_OK       已完成调用，仍须检查本拍故障。
 * @retval PE_INVALID  缺少必要对象或实例、版本无效。
 *
 * @pre 单写者独占实例。参数与输入同步只读，状态和输出独立，时间戳同源且以 μs 计。
 * @post 正常返回后读取 Out 中的故障字、模式与门极请求。可诊断的参数失配通过配置故障报告。
 */
Enum_Status Drive_Ctrl_Step(Struct_Drive_State *State, const Struct_Drive_Param *Param,
                            const Struct_Drive_In *In, bool is_Spd_Due, Struct_Drive_Out *Out);

/**
 * @brief 检查速度资格和外部时标，计算两组绕组各自的变换角。
 *
 * @param[in]   Param   已构建的整机参数组
 * @param[in]   Timing  位置、采样、装载与作用中心时标，μs
 * @param[in]   Motion  本拍电角、转速及速度就绪标志
 * @param[out]  Out     两桥采样角与作用中心角，rad
 *
 * @return 两组预测均可用时为 true。
 */
bool Phs_Ang_Step(const Struct_Drive_Param *Param, const Struct_Timing *Timing, Struct_Motion Motion,
                  Struct_Phs_Ang *Out);

/**
 * @brief 在速度任务到期时按拍初反馈调节转矩。
 *
 * @param[in,out]  State    速度调节与转矩斜坡状态
 * @param[in]      Param    已构建的整机参数组
 * @param[in]      In       包含目标转速（r/min）、事件号与微秒时标的输入快照
 * @param[in]      Trq_Lim  本拍含零的有效转矩区间，N·m
 * @param[in]      Old_Spd  拍初速度反馈，r/min
 *
 * @retval true   已更新速度调节结果。
 * @retval false  输入或调节结果无效。
 *
 * @pre 调用方按速度周期调度并提供本拍有效转矩区间。
 * @post 成功时记录转矩、事件号及生成时刻，供后续非速度拍保持。
 */
bool Spd_Ctrl_Step(Struct_Spd_State *State, const Struct_Drive_Param *Param, const Struct_Drive_In *In,
                   Struct_Range Trq_Lim, float Old_Spd);

/**
 * @brief 在本拍限矩区间内处理转矩请求和斜坡。
 *
 * @param[in,out]  State    速度调节与转矩斜坡状态
 * @param[in]      Param    已构建的整机参数组
 * @param[in]      Trq_Lim  本拍含零的有效转矩区间，N·m
 * @param[in]      Trq_Req  限幅前的转矩请求，N·m
 * @param[out]     Trq      经过斜坡和限幅的转矩，N·m
 *
 * @retval true   已写出本拍转矩。
 * @retval false  输入或斜坡结果无效。
 *
 * @note 转矩步长为零时直接使用限幅目标，不推进斜坡历史。
 */
bool Trq_Cmd_Step(Struct_Spd_State *State, const Struct_Drive_Param *Param, Struct_Range Trq_Lim,
                  float Trq_Req, float *Trq);

/**
 * @brief 从独立命令生成带事件和来源标识的本拍电流给定。
 *
 * @param[in]      Param      已构建的整机参数组
 * @param[in]      In         本拍整机输入快照
 * @param[in]      Motion     本拍电角、转速及速度就绪标志
 * @param[in,out]  Spd_State  读取速度环保持值，按需更新转矩斜坡
 * @param[out]     Out        本拍四轴给定、转矩与有效性记录
 *
 * @retval true   本拍给定有效。
 * @retval false  输入、命令、运动量或斜坡条件无效。
 *
 * @post 失败时可写的 Out 保持无效。运动量检查失败前，转矩斜坡可能已经推进。
 * @note 速度模式使用仍在有效期内的转矩保持值，给定来源事件与当前事件可不同。
 */
bool Cur_Cmd_Step(const Struct_Drive_Param *Param, const Struct_Drive_In *In, Struct_Motion Motion,
                  Struct_Spd_State *Spd_State, Struct_Cur_Cmd *Out);

/**
 * @brief 独立执行电机给定、调节和状态提交。
 *
 * @param[in,out]  State       本实例的整机运行与故障状态
 * @param[in]      Param       已构建的整机参数组
 * @param[in]      In          本拍整机输入快照
 * @param[in]      is_Spd_Due  本拍是否到达速度调节时刻
 * @param[in]      Old_Spd     拍初速度反馈，r/min
 * @param[in,out]  Out         读取运动反馈、故障和等待状态，写回给定、调节结果及执行请求
 *
 * @pre 调用方提供当前模式、拍初速度、有效运动反馈和独立的本拍输出区。
 * @note 由调用方传入速度任务是否到期。该入口不推进整机状态机。
 */
void Mtr_Ctrl_Step(Struct_Drive_State *State, const Struct_Drive_Param *Param, const Struct_Drive_In *In,
                   bool is_Spd_Due, float Old_Spd, Struct_Drive_Out *Out);

/**
 * @brief 根据本拍执行条件提交电流环状态和 PWM 请求。
 *
 * 故障或非 PWM 模式下只复位电流状态并返回，已有请求保持原值。
 * 调节时任一桥跨度受限就保持四轴拍初积分，仅 PI 限幅仍提交调节器给出的候选。
 *
 * @param[in,out]  State         电流环积分与前拍反馈资格
 * @param[in]      In            提供本拍装载号和时钟域的输入快照
 * @param[in]      e_Gate        本拍拟提交的门极模式
 * @param[in]      is_Boot_Hold  自举交接期间是否保持六相 50% 占空比
 * @param[in,out]  Out           本拍调节和调制候选，写回执行请求与限幅标志
 *
 * @pre 调用方已清空本拍 Gate_Req。调节和调制候选来自同一控制拍，门极模式已确定。
 * @post 无故障的 PWM 拍建立反馈资格。未调节时积分归零，自举保持时请求六相 50% 占空比。
 *       未调节且无自举保持时不写请求。
 * @note 本函数只提交候选，不重复执行 PI 或调制。
 */
void Cur_Ctrl_Commit(Struct_Cur_Ctrl_State *State, const Struct_Drive_In *In, Enum_Gate e_Gate, bool is_Boot_Hold,
                     Struct_Drive_Out *Out);

/**
 * @brief 锁存整拍故障并同步输出模式。
 *
 * @param[in,out]  State  本实例的整机运行与故障状态
 * @param[in]      In     本拍整机输入快照
 * @param[in,out]  Out    本拍模式、控制结果、执行请求与故障记录
 *
 * @pre 本拍反馈诊断和电机计算均已结束。
 * @post 分别保存两桥本轮首次确认的过欠压事件。无故障时沿用当前模式。
 */
void Drive_Flt_Finish(Struct_Drive_State *State, const Struct_Drive_In *In, Struct_Drive_Out *Out);

#endif
