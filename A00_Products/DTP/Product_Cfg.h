/* SPDX-License-Identifier: Apache-2.0 */
#ifndef PRODUCT_CFG_H
#define PRODUCT_CFG_H

#include "Mtr_Param.h"
#include "Cur_Cmd_Gen.h"

/* 默认选机 | 型号见 Mtr_Param.c。构建可预定义 CFG_MOTOR，仿真工况可另选 ID。 */
#ifndef CFG_MOTOR
#define CFG_MOTOR MTR_DTPPMSM_01
#endif

#define PE_MOTION_WINDOW 10U /* 控制测速固定相隔十拍 */

/* 两路母线共用同一组保护参数。零时长表示当前有效样本即可确认。 */
/* 配置中的时间间隔用 μs，派生周期及预测偏移用 s。 */
typedef struct {
    float Dc_Bus_Under_Volt, Dc_Bus_Over_Volt; /* V，动作包含等号 */
    uint32_t On_Time, Off_Time; /* 动作及恢复确认时长，µs */
    bool is_F16_Masked;
} Struct_Common_Flt_Cfg;

typedef struct {
    float Dc_Bus_Volt_Min; /* V，仅供调制换算 */
} Struct_Mod_Cfg;

typedef struct {
    Enum_Mtr_ID e_Mtr;
    uint32_t PWM_Period, Timeout, Pred_Time, Skew_Time, Cmd_Time; /* μs，Cmd_Time 也限定速度环输出的保持时间 */
    uint16_t Spd_Div, Spd_Phase;
    float Theta_Elec_Offs, Theta_Mech_Step_Max, Spd_Prot_Fil_Tau; /* 电角零偏 rad、机械步进上限 rad、超速检测滤波 s */
    float Spd_Kp, Spd_Ki, Spd_Rate, Spd_Max; /* N·m/(r/min)、每秒积分、(r/min)/s、r/min */
    float Trq_Rate; /* N·m/s，0 表示本产品未选斜坡 */
    float Release, Sustained, Instant; /* 相电流保护，A */
    uint32_t On_Time, Off_Time;
    Struct_Common_Flt_Cfg Common_Flt;
    Struct_Mod_Cfg Mod;
    bool is_Bootstrap;
    bool is_CAN_Rst_Authorized; /* 仅软件复位，默认不授权 */
    uint32_t Charge_Time; /* 自举入态到 Run 的时长，μs */
    Struct_Bridge Bridge[2];
    Struct_Cur_Cmd_Cfg Cur_Cmd_Cfg;
    Struct_Axes Kp, Ki; /* V/A、V/(A·s) */
    float Cur_PI_Volt_Max;
    bool is_Decouple;
    uint32_t Startup_Timeout; /* PE_INIT、PE_ADC_CALIB 各自的期限，零沿用 Timeout */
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

/* 全部为 PC 合成配置。不能直接用于驱动功率级。 */
Struct_Drive_Cfg Product_Cfg_Default(void);
bool ASW_Param_Build(const Struct_Drive_Cfg *Cfg, uint32_t Ver, Struct_Drive_Param *Out);

#endif
