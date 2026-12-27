/* SPDX-License-Identifier: Apache-2.0 */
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

/* 每个进程只调用一次。0 通过，1 断言失败，2 未知用例。 */
TEST_API int Test_Case_Step(const char *Case_Name);

#endif
