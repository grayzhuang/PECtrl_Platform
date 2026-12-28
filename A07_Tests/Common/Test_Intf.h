/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file Test_Intf.h
 * @brief 主机测试动态库的用例分派接口。
 */

#ifndef TEST_INTF_H
#define TEST_INTF_H

#include "Test_Common.h"

#if defined(_WIN32)
#define TEST_API __declspec(dllexport)
#else
#define TEST_API __attribute__((visibility("default")))
#endif

/* 每个测试库只有一个分派文件。配置标记只读，顺序为 UT、IT。 */
TEST_API const char Test_Profile[3] = PE_TEST_PROFILE;

/**
 * @brief 按用例名分派本测试库中的场景。
 *
 * @param[in]  Case_Name  测试清单中的用例选择名
 *
 * @retval 0  通过。
 * @retval 1  断言失败。
 * @retval 2  未知用例。
 *
 * @pre 每个测试进程只调用一次，选择名由测试清单提供。
 */
TEST_API int Test_Case_Step(const char *Case_Name);

#endif
