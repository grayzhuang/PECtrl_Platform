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

/* Release 模式同样执行，报告首个不一致。 */
#define CHECK(expr) do { if (!(expr)) { \
    fprintf(stderr, "%s:%d %s\n", __FILE__, __LINE__, #expr); return 1; \
} } while (0)
#define NEAR(a,b) (fabs((double)(a) - (double)(b)) <= 0.00001)

#endif
