/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file Test_PC_Tools.c
 * @brief PC 演示和电机参数导出入口的进程内测试。
 */

#include "Test_Intf.h"

/**
 * @brief 调用重命名后的电机快照导出程序。
 *
 * 测试目标对原入口分别命名，两个命令行目标仍各自定义 main。
 *
 * @param[in]  argc  含程序名的参数个数
 * @param[in]  argv  程序名与待导出电机的名称
 *
 * @retval 0  导出成功。
 * @retval 1  标准输出写入失败。
 * @retval 2  参数个数错误或型号未知。
 * @retval 3  产品参数构建失败。
 */
int Test_Export_Mtr_Main(int argc, char **argv);

/**
 * @brief 调用重命名后的单回路演示程序。
 *
 * @param[in]  argc  含程序名的参数个数
 * @param[in]  argv  程序名与可选的 winding 或 buck 模式
 *
 * @retval 0  执行成功。
 * @retval 1  自检失败。
 * @retval 2  用法错误。
 */
int Test_Loop_Demo_Main(int argc, char **argv);

/** @brief 调用测试构建中重命名的两个程序入口，核对未知型号退出码、演示自检和标准输出状态。 */
int Test_Case_Step(const char *Case_Name)
{
    if (strcmp(Case_Name, "unknown_motor") == 0) {
        char *Args[] = {"pe_export_motor", "unknown", NULL};
        CHECK(Test_Export_Mtr_Main(2, Args) == 2);
        return 0;
    }

    char *Args[] = {"pe_demo", NULL, NULL};
    if (strcmp(Case_Name, "winding") == 0) Args[1] = "winding";
    else if (strcmp(Case_Name, "buck") == 0) Args[1] = "buck";
    else if (strcmp(Case_Name, "demo_selfcheck") != 0) return 2;

    CHECK(Test_Loop_Demo_Main(Args[1] ? 2 : 1, Args) == 0);
    CHECK(fflush(stdout) == 0 && !ferror(stdout));
    return 0;
}
