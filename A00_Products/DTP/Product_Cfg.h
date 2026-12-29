/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file Product_Cfg.h
 * @brief 双三相产品默认配置、参数校验与离散系数构建接口。
 */

#ifndef PRODUCT_CFG_H
#define PRODUCT_CFG_H

#include "Mtr_Param.h"
#include "DTP_PMSM/DTP_PMSM_Cur_Cmd_Gen.h"

/* 型号表见 Mtr_Param.c。可预定义 CFG_MOTOR，主机工况可在初始化前另选 ID。 */
#ifndef CFG_MOTOR
#define CFG_MOTOR MTR_DTPPMSM_01
#endif

#define PE_MOTION_WINDOW 10U /* 控制测速固定相隔十拍 */

/* 两路母线共用同一组保护参数。零时长表示当前有效样本即可确认。 */
/* 配置中的时间间隔用 μs，派生周期及预测偏移用 s。 */
typedef struct {
    float Dc_Bus_Under_Volt, Dc_Bus_Over_Volt; /* V，动作包含等号 */
    uint32_t On_Time, Off_Time; /* 动作及恢复确认时长，µs */
    bool is_F16_Masked; /* 屏蔽板端 CAN 断联触发的 F16 故障，心跳跟踪与断联记录仍运行。 */
} Struct_Common_Flt_Cfg;

typedef struct {
    float Dc_Bus_Volt_Min; /* V，仅供调制换算 */
} Struct_Mod_Cfg;

typedef struct {
    Enum_Mtr_ID e_Mtr; /* 初始化选择的电机型号，实例使用期间固定。 */
    uint32_t PWM_Period, Timeout, Pred_Time, Skew_Time, Cmd_Time; /* μs，Cmd_Time 也限定速度环输出的保持时间 */
    uint16_t Spd_Div, Spd_Phase; /* 速度环分频拍数与触发相位，相位从 0 起且小于分频拍数。 */
    float Theta_Elec_Offs, Theta_Mech_Step_Max, Spd_Prot_Fil_Tau; /* 电角零偏 rad、机械步进上限 rad、超速检测滤波 s */
    float Spd_Kp, Spd_Ki, Spd_Rate, Spd_Max; /* N·m/(r/min)、每秒积分、(r/min)/s、r/min */
    float Trq_Rate; /* N·m/s，0 表示本产品未选斜坡 */
    float Release, Sustained, Instant; /* 相电流保护，A */
    uint32_t On_Time, Off_Time; /* 持续过流动作与恢复确认时间，μs。母线计时见 Common_Flt。 */
    Struct_Common_Flt_Cfg Common_Flt;
    Struct_Mod_Cfg Mod;
    bool is_Bootstrap;
    bool is_CAN_Rst_Authorized; /* 仅软件复位，默认不授权 */
    uint32_t Charge_Time; /* 自举入态到 Run 的时长，μs */
    Struct_Bridge Bridge[2]; /* 依次为 ABC、UVW 两桥的电流和占空比约束。 */
    Struct_Cur_Cmd_Cfg Cur_Cmd_Cfg;
    Struct_Axes Kp, Ki; /* V/A、V/(A·s) */
    float Cur_PI_Volt_Max; /* 四轴 PI 各自对称限幅的幅值，V，前馈叠加与桥侧调制另行处理。 */
    bool is_Decouple;
    uint32_t Startup_Timeout; /* 初始化与校零各自的期限，μs。零时通用入口沿用 Timeout，板端初始化另设启动期限。 */
} Struct_Drive_Cfg;

typedef struct {
    Struct_Drive_Cfg Cfg;
    Struct_Mtr Mtr;
    Struct_Cur_Gain Gain;
    Struct_Base_Lim Base;
    float Spd_Inc, Trq_Inc; /* 每次任务的斜坡步长，r/min、N·m */
    float Sample_Time_Offs, Center_Time_Offs; /* 本地原码相对位置锁存的预测时间，s */
    float Ts, Spd_Ts; /* PWM 周期与速度环周期，s */
    float Spd_Ki_Ts, Spd_Prot_Fil_Coff, Wdg_Shift; /* Wdg_Shift 为绕组电角偏移，rad */
    float Spd_Ctrl_Scale, Spd_Prot_Scale; /* 十拍、单拍机械位移 rad 转 r/min */
    float Omega_Elec_Scale, Spd_Ctrl_Fil_Coff; /* r/min 转电气 rad/s、控制测速每级低通系数 */
    uint32_t Ver, Derived_Ver; /* 仅完整构建成功后，两者才同版 */
} Struct_Drive_Param;

/**
 * @brief 由原始增益和本实例周期准备所选 PI 的实际系数。
 *
 * @param[in,out] Param 待发布组，Ts 和 Spd_Ts 已由配置建立，单位 s
 * @param[in]     Axes  位 0～3 按 MD、MQ、DD、DQ 选取电流轴
 * @param[in]     Spd   是否处理速度环
 * @return 原值非负有限且离散量有限时为真。失败后不得发布该工作区。
 */
bool PI_Param_Prepare(Struct_Drive_Param *Param, uint16_t Axes, bool Spd);

/** @brief 以示例产品的单拍输出余量筛查已离散化的选中轴，不代表实机稳定性认证。 */
bool PI_Tune_Valid(const Struct_Drive_Param *Param, uint16_t Axes, bool Spd);

/**
 * @brief 装配软件验证用的默认产品配置。
 *
 * 全部为 PC 合成配置。不能直接用于驱动功率级。
 *
 * @return 尚未构建离散系数的配置副本。
 */
Struct_Drive_Cfg Product_Cfg_Default(void);

/**
 * @brief 核验产品约束，计算周期相关增益和限值后一次写出参数组。
 *
 * @param[in]   Cfg  产品原始配置
 * @param[in]   Ver  待构建的非零版本号
 * @param[out]  Out  含派生系数和版本的完整参数组
 *
 * @retval true   已构建并写出指定版本的运行参数。
 * @retval false  输入、输出地址或派生量无效，不写输出。
 */
bool ASW_Param_Build(const Struct_Drive_Cfg *Cfg, uint32_t Ver, Struct_Drive_Param *Out);

#endif
