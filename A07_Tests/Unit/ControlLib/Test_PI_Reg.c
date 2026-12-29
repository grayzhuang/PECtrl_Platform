/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file Test_PI_Reg.c
 * @brief 离散 PI 的限幅、积分与异常输入测试。
 *
 * @note 无参 int 检查函数以 0 表示通过，非零表示失败。
 */

#include "Test_Intf.h"
#include "Common/Regulator/PI_Reg.h"
#include "Common/Regulator/PI_Reg_Internal.h"
#include <float.h>

/** @brief 检查 PI 饱和、反向解饱和与边界积分。 */
static int Test_PI_Lim(void)
{
    float U, Next;
    /* 独立双边投影，逐轴检查边界、反向积分和零增量。 */
    for (int i=-4;i<=4;++i) for (int E=-6;E<=6;++E) {
        const float Raw=i+0.5f*E, Inc=0.75f*E;
        const float Delta=Inc>0 ? fmaxf(0,fminf(Inc,3-Raw)) : fminf(0,fmaxf(Inc,-3-Raw));
        float Actual;
        CHECK(PI_Axis_Step((float)E,0.5f,0.75f,-3,3,(float)i,&U,&Next,&Actual));
        CHECK(Actual==Raw && U==fmaxf(-3,fminf(Raw,3)) && Next==i+Delta);
    }
    CHECK(PI_Reg_Step(2, 1, 0.5f, -3, 3, 0, &U, &Next) == 1U);
    CHECK(U == 2 && Next == 1);
    CHECK(PI_Reg_Step(4, 1, 0.5f, -3, 3, Next, &U, &Next) == 1U);
    CHECK(U == 3 && Next == 1);
    CHECK(PI_Reg_Step(-4, 1, 0.5f, -3, 3, Next, &U, &Next) == 1U);
    CHECK(U == -3 && Next == 1);
    CHECK(PI_Reg_Step(-1, 1, 0.5f, -3, 3, Next, &U, &Next) == 1U);
    CHECK(U == 0 && Next == 0.5f);
    CHECK(PI_Reg_Step(1, 0, 10, 0, 1, 0.75f, &U, &Next) == 1U);
    CHECK(U == 0.75f && Next == 1);
    CHECK(PI_Reg_Step(-1, 0, 10, 0, 1, Next, &U, &Next) == 1U);
    CHECK(U == 1 && Next == 0);
    return 0;
}

/** @brief 预填不同旧值，区分空指针或同址时不写、数值无效时两项清零。 */
static int Test_Bad_In(void)
{
    float U = 1, Next = 1;
    CHECK(PI_Reg_Step(1, 1, 1, 1, 1, 0, &U, &Next) == 0U);
    CHECK(U == 0 && Next == 0);
    CHECK(PI_Reg_Step(NAN, 1, 1, -1, 1, 0, &U, &Next) == 0U);
    CHECK(PI_Reg_Step(1, -1, 1, -1, 1, 0, &U, &Next) == 0U);
    CHECK(PI_Reg_Step(1, 1, INFINITY, -1, 1, 0, &U, &Next) == 0U);
    CHECK(PI_Reg_Step(FLT_MAX, 2, 1, -1, 1, 0, &U, &Next) == 0U);
    CHECK(!PI_Reg_Step(1,NAN,1,-1,1,0,&U,&Next));
    CHECK(!PI_Reg_Step(1,1,-1,-1,1,0,&U,&Next));
    CHECK(!PI_Reg_Step(1,1,1,-INFINITY,1,0,&U,&Next));
    CHECK(!PI_Reg_Step(1,1,1,-1,INFINITY,0,&U,&Next));
    CHECK(!PI_Reg_Step(1,1,1,-1,1,NAN,&U,&Next) && U==0 && Next==0);
    U = 7; Next = 8;
    CHECK(!PI_Reg_Step(1,1,1,-1,1,0,&U,NULL));
    CHECK(PI_Reg_Step(1, 1, 1, -1, 1, 0, NULL, &Next) == 0U);
    CHECK(PI_Reg_Step(1, 1, 1, -1, 1, 0, &U, &U) == 0U);
    CHECK(U == 7 && Next == 8);
    CHECK(PI_Reg_Step(1, 1, 1, 2, -2, 0, &U, &Next) == 0U && U == 0 && Next == 0);
    CHECK(PI_Reg_Step(2, 1, FLT_MAX, -2, 2, 0, &U, &Next) == 0U && U == 0 && Next == 0);
    /* 余量先舍入，再加旧值仍可能溢出。 */
    U=7; Next=8;
    CHECK(!PI_Reg_Step(1,0,FLT_MAX,0,FLT_MAX,0x1.8p+104f,&U,&Next));
    CHECK(!U && !Next);
    return 0;
}

/** @brief 按用例名执行离散 PI 的限幅、积分与异常输入测试。 */
int Test_Case_Step(const char *Case_Name)
{
    if (strcmp(Case_Name, "pi") == 0) return Test_PI_Lim();
    if (strcmp(Case_Name, "invalid") == 0) return Test_Bad_In();
    return 2;
}
