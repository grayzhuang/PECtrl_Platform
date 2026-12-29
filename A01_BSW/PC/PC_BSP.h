/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file PC_BSP.h
 * @brief 单回路 PC 示例的内存采样与执行器输出接口。
 */

#ifndef PC_BSP_H
#define PC_BSP_H

#include "BSP_Intf.h"

/* 仅用于 PC 回放。产品端可以提供另一份 BSP_Intf.h 实现。 */
struct Struct_Board {
    Struct_Sample Sample; /* 主机在调度前写入，本拍 BSP_Read 按值取样。 */
    Struct_Loop_Out Out; /* BSP_Write 更新最近一次请求，主机在调度返回后读取。 */
};

#endif
