/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file Mtr_Param.c
 * @brief 双三相电机参数记录、型号检索与电感基准换算。
 */

#include "Mtr_Param.h"
#include <stddef.h>
#include <math.h>

/* 电机参数库 | 默认型号在 Product_Cfg.h 选择。以下为两组对称、星点悬浮的合成电机。
 * 每台只填一种电感。未选的字段保持零，Mtr_Param_Convert 统一换算为共差模电感。 */
static const Struct_Mtr_Param Mtr_Lib[] = {
    /* 01  DTPPMSM_01 · 共差模电感 ----------------------------------------- */
    {
        .e_ID      = MTR_DTPPMSM_01,
        .Name      = "DTPPMSM_01",        /* 主机选机和快照使用的名称 */
        .Ver       = 1U,                  /* 电机参数版本 */

        .Np        = 4U,                  /* 极对数 */
        .Rs        = 0.1f,                /* 每相电阻，Ω */
        .Psif      = 0.05f,               /* 每组永磁磁链，Wb */
        .Wdg_Shift = PE_PI_DIV_6_F,       /* 两组绕组的电角偏移，rad */
        .J         = 0.01f,               /* 转子转动惯量，kg·m² */

        .e_Basis   = MTR_MODAL,
        .Modal.X   = {
            [PE_MD] = 0.002f,             /* 共模 d 轴，H */
            [PE_MQ] = 0.002f,             /* 共模 q 轴，H */
            [PE_DD] = 0.001f,             /* 差模 d 轴，H */
            [PE_DQ] = 0.001f,             /* 差模 q 轴，H */
        },
    },

    /* 02  DTPPMSM_02 · 自感与互感 ----------------------------------------- */
    {
        .e_ID      = MTR_DTPPMSM_02,
        .Name      = "DTPPMSM_02",        /* 主机选机和快照使用的名称 */
        .Ver       = 1U,                  /* 电机参数版本 */

        .Np        = 5U,                  /* 极对数 */
        .Rs        = 0.2f,                /* 每相电阻，Ω */
        .Psif      = 0.04f,               /* 每组永磁磁链，Wb */
        .Wdg_Shift = PE_PI_DIV_6_F,       /* 两组绕组的电角偏移，rad */
        .J         = 0.015f,              /* 转子转动惯量，kg·m² */

        .e_Basis   = MTR_SELF_MUTUAL,
        .Self_Dx   = 0.002f,              /* d 轴自感，H */
        .Self_Qx   = 0.003f,              /* q 轴自感，H */
        .Mutual_Dx = 0.0005f,             /* d 轴互感，H */
        .Mutual_Qx = 0.001f,              /* q 轴互感，H */
    },
};

/* 查找与换算 -------------------------------------------------------------- */

/** @brief 扫描只读记录表，第二次匹配同一型号时拒绝返回歧义记录。 */
const Struct_Mtr_Param *Mtr_Param_Find(Enum_Mtr_ID e_Mtr_ID)
{
    const Struct_Mtr_Param *Found = NULL;
    for (size_t i = 0; i < sizeof Mtr_Lib / sizeof Mtr_Lib[0]; ++i) {
        if (Mtr_Lib[i].e_ID != e_Mtr_ID) continue;
        if (Found) return NULL;
        Found = &Mtr_Lib[i];
    }
    return Found;
}

/** @brief 自感加互感得到共模电感，自感减互感得到差模电感。直接给模态量时拒绝混填另一组。 */
bool Mtr_Param_Convert(const Struct_Mtr_Param *Record, Struct_Mtr *Mtr)
{
    if (!Record || !Mtr || !Record->Ver || !Record->Name || !Record->e_ID ||
        Record->Wdg_Shift != PE_PI_DIV_6_F || !isfinite(Record->J) || Record->J <= 0) return false;
    Struct_Mtr Cand = {Record->Rs, Record->Psif, Record->Modal, Record->Np};
    if (Record->e_Basis == MTR_SELF_MUTUAL) {
        for (int i = 0; i < PE_AXES; ++i) if (Record->Modal.X[i] != 0) return false;
        Cand.Inductance = (Struct_Axes){{Record->Self_Dx + Record->Mutual_Dx, Record->Self_Qx + Record->Mutual_Qx,
                                 Record->Self_Dx - Record->Mutual_Dx, Record->Self_Qx - Record->Mutual_Qx}};
    } else if (Record->e_Basis != MTR_MODAL || Record->Self_Dx || Record->Self_Qx || Record->Mutual_Dx || Record->Mutual_Qx)
        return false;
    if (!Mtr_Valid(&Cand)) return false;
    *Mtr = Cand;
    return true;
}
