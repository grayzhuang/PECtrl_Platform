/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file Mtr_Param.h
 * @brief 双三相电机参数记录、型号检索与电感基准换算接口。
 */

#ifndef MTR_PARAM_H
#define MTR_PARAM_H

#include "DTP_PMSM/DTP_PMSM_Ctrl.h"

typedef enum { MTR_NONE = 0, MTR_DTPPMSM_01 = 1, MTR_DTPPMSM_02 = 2 } Enum_Mtr_ID;
typedef enum { MTR_MODAL = 1, MTR_SELF_MUTUAL = 2 } Enum_Mtr_Basis;

typedef struct {
    Enum_Mtr_ID e_ID;
    const char *Name;
    uint16_t Ver, Np; /* 电机库记录版本与极对数，记录版本独立于 RTE 活动参数版。 */
    float Rs, Psif, Wdg_Shift, J; /* 每相 Ω、每组 Wb、电角 rad、kg·m² */
    Enum_Mtr_Basis e_Basis; /* 只填写所选基准的数据，另一组全部置零。 */
    Struct_Axes Modal; /* 共模 d、q 和差模 d、q 轴电感，H */
    float Self_Dx, Self_Qx, Mutual_Dx, Mutual_Qx; /* H，与 Modal 互斥 */
} Struct_Mtr_Param;

/**
 * @brief 按型号检索唯一的只读电机记录。
 *
 * @param[in]  e_Mtr_ID  待查询的电机型号
 *
 * @return 静态记录地址，缺失或型号重复时为 NULL。
 */
const Struct_Mtr_Param *Mtr_Param_Find(Enum_Mtr_ID e_Mtr_ID);

/**
 * @brief 核对电机记录并将所选电感基准统一为共差模参数。
 *
 * @param[in]   Record  参数库中的原始电机记录
 * @param[out]  Mtr     共差模基准下的电机参数
 *
 * @retval true   已写出整组电机参数。
 * @retval false  地址、记录或换算结果无效，不写输出。
 */
bool Mtr_Param_Convert(const Struct_Mtr_Param *Record, Struct_Mtr *Mtr);

#endif
