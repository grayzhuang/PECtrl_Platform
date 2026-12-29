/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file Test_Common.h
 * @brief 主机测试共用的断言与失败定位宏。
 */

#ifndef TEST_COMMON_H
#define TEST_COMMON_H

#include <math.h>
#include <stdio.h>
#include <string.h>

/* 仅用于可返回整数状态的测试函数。Release 同样执行，首错打印文件、行号和表达式后返回 1。 */
#define CHECK(expr) do { if (!(expr)) { \
    fprintf(stderr, "%s:%d %s\n", __FILE__, __LINE__, #expr); return 1; \
} } while (0)
/* 转为 double 后比较绝对误差，包含 0.00001 端点，不随被测量幅值缩放。 */
#define NEAR(a,b) (fabs((double)(a) - (double)(b)) <= 0.00001)

#endif
