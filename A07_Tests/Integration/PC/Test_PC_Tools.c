/* SPDX-License-Identifier: Apache-2.0 */
#include "Test_Intf.h"

/* 测试目标对原入口分别命名，两个命令行目标仍各自定义 main。 */
int Test_Export_Mtr_Main(int argc, char **argv);
int Test_Loop_Demo_Main(int argc, char **argv);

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
