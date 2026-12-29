/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file DTP_PMSM_Ctrl.h
 * @brief 双三相坐标变换、四轴电压解耦与电流 PI 调节接口。
 *
 * 所有指针必须有效，输入与输出分离。false 时丢弃整组。
 * 变换角为已扣除对应绕组偏移的电角，rad。电角速度单位为 rad/s。
 */

#ifndef DTP_PMSM_CTRL_H
#define DTP_PMSM_CTRL_H

#include "DTP/DTP_PWM_Mod.h"
#include <stdint.h>

/* 两组相轴均已对齐。轴序固定，电流取相峰值 A，电压取 V。 */
enum { PE_MD, PE_MQ, PE_DD, PE_DQ, PE_AXES };
typedef struct { float X[PE_AXES]; } Struct_Axes;
typedef struct { float Dx, Qx; } Struct_Dq;
typedef struct {
    float Rs, Psif; /* 每相 Ω，每组 Wb */
    Struct_Axes Inductance;      /* 模态 H */
    uint16_t Np; /* 极对数。 */
} Struct_Mtr;
typedef struct {
    Struct_Axes Kp, Ki_Ts; /* 比例增益和已乘电流环周期的积分增益，均为 V/A。 */
    Struct_Range Volt[PE_AXES]; /* 按四轴顺序给出 PI 电压闭区间，V，约束叠加前馈之前的输出。 */
    bool is_Decouple; /* 关闭时四轴前馈电压全为零。 */
} Struct_Cur_Gain;
typedef struct {
    /* PI 限幅前电压、限幅后叠加前馈得到的指令和积分候选均以 V 计。 */
    Struct_Axes Volt_Cmd, Integral_Cand, Volt_PI_Pre_Sat, Volt_Ff;
    uint16_t PI_Lim_Mask; /* 位 0～3 依次表示共模 d、q 和差模 d、q 的 PI 输出发生裁剪。 */
} Struct_Cur_Reg;

/**
 * @brief 检查极对数、相电阻、磁链及四轴电感。
 *
 * @param[in]  Mtr  共差模基准下的电机参数
 *
 * @return 电机参数满足算法输入范围时为 true。
 */
bool Mtr_Valid(const Struct_Mtr *Mtr);

/**
 * @brief 检查单桥电流峰值和占空比上下界。
 *
 * @param[in]  Bridge  单桥电流峰值与占空比范围
 *
 * @return 峰值和占空比区间均合法时为 true。
 */
bool Bridge_Valid(const Struct_Bridge *Bridge);

/**
 * @brief 将两组对齐的 dq 分量转换为共模与差模分量。
 *
 * @param[in]   Pair  按 ABC、UVW 排列的两组 dq 分量
 * @param[out]  Axes  共模 d、q 与差模 d、q 分量，与对应相分量同单位
 *
 * @return 两组半和与半差均有限时写出并返回 true。地址无效或计算失败时保留原输出。
 *
 * @note 差模固定取 UVW 减 ABC 后除以二，两组 dq 量须先对齐各自的绕组相轴。
 */
bool TransCmdm(const Struct_Dq Pair[2], Struct_Axes *Axes);

/**
 * @brief 由共差模四轴量恢复两组 dq 分量。
 *
 * @param[in]   Axes  共模 d、q 与差模 d、q 分量，与对应相分量同单位
 * @param[out]  Pair  按 ABC、UVW 排列的两组 dq 分量
 *
 * @return 共模减差模得到 ABC，共模加差模得到 UVW。两组均有限时写出并返回 true，失败保留原输出。
 */
bool iTransCmdm(const Struct_Axes *Axes, Struct_Dq Pair[2]);

/**
 * @brief 将六相瞬时值按两组电角变换到同步共差模坐标系。
 *
 * @param[in]   Phs         按 ABCUVW 排列的六相分量
 * @param[in]   Theta_Elec  扣除对应绕组相移后的两组电角，rad
 * @param[out]  Axes        共模 d、q 与差模 d、q 分量，与对应相分量同单位
 *
 * @return 两角可回绕且四轴结果有限时写出并返回 true，失败保留原输出。
 *
 * @note 采用等幅变换，正电角沿相轴正向旋转，q 轴投影取负正弦。每组三相的零序分量不保留。
 */
bool Phs_To_Axes(const Struct_Phs *Phs, const float Theta_Elec[2], Struct_Axes *Axes);

/**
 * @brief 将共差模四轴量逆变换为 ABC、UVW 六相瞬时值。
 *
 * @param[in]   Axes        共模 d、q 与差模 d、q 分量，与对应相分量同单位
 * @param[in]   Theta_Elec  扣除对应绕组相移后的两组电角，rad
 * @param[out]  Phs         按 ABCUVW 排列的六相分量
 *
 * @return 两组角度与六相结果均有效时写出并返回 true，失败保留原输出。
 *
 * @note 每组按零序为零重建，输入含零序的三相量经正逆变换后只能恢复其非零序部分。
 */
bool Axes_To_Phs(const Struct_Axes *Axes, const float Theta_Elec[2], Struct_Phs *Phs);

/**
 * @brief 校验电机和运动输入后整组写出解耦电压。
 *
 * @param[in]   Mtr         共差模基准下的电机参数
 * @param[in]   Fbk         四轴电流反馈，A
 * @param[in]   Omega_Elec  电角速度，rad/s
 * @param[out]  Out         共差模四轴解耦电压，V
 *
 * @return 四轴解耦结果有效时为 true。
 */
bool Cur_Decouple_Step(const Struct_Mtr *Mtr, Struct_Axes Fbk, float Omega_Elec, Struct_Axes *Out);

/**
 * @brief 计算四轴电流 PI、前馈电压与积分候选。
 *
 * @param[in]   Mtr           共差模基准下的电机参数
 * @param[in]   Gain          各轴 PI 增益、输出限幅及解耦选项
 * @param[in]   Ref           四轴电流给定，A
 * @param[in]   Fbk           四轴电流反馈，A
 * @param[in]   Omega_Elec    电角速度，rad/s
 * @param[in]   Integral_Old  四轴拍初积分电压，V
 * @param[out]  Out           四轴调节电压和下一拍积分候选，V
 *
 * @retval true   四轴均已计算完成。
 * @retval false  输入无效或计算结果非有限。
 *
 * @pre 四轴输入在本次调用内只读，允许相互重用，均不得与 Out 重叠。
 * @post 失败保留原输出。成功只产生积分候选，跨拍积分由调用方提交。
 */
bool Cur_Ctrl_By_Ref_Step(const Struct_Mtr *Mtr, const Struct_Cur_Gain *Gain, const Struct_Axes *Ref,
                          const Struct_Axes *Fbk, float Omega_Elec, const Struct_Axes *Integral_Old,
                          Struct_Cur_Reg *Out);

#endif
