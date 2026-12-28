/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file Test_DTP_Link.c
 * @brief 双三相目标代码的离线链接探针。
 */

#include "Drive_RTE.h"

/* F28335 离线链接探针。没有中断向量和外设绑定，不可作为固件使用。 */
static Struct_Drive_RTE Drive;
static Struct_Drive_In Sample;
static Struct_Drive_Out Out;
static Struct_Window_State Window;
static Struct_Drive_Cfg Cfg;

/**
 * @brief 引用整机初始化与单步入口以验证目标链接依赖。
 *
 * @return 初始化失败返回 1，否则返回单步调用状态。
 */
int main(void)
{
    Cfg = Product_Cfg_Default();
    if (Drive_RTE_Init(&Drive, &Cfg, 1, 0, 1) != PE_OK) return 1;
    return (int)Drive_RTE_Step(&Drive, &Sample, &Window, &Out);
}
