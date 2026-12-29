/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file Test_DTP_Trans.c
 * @brief 双三相坐标变换和相角系数测试。
 *
 * @note 无参 int 检查函数以 0 表示通过，非零表示失败。
 */

#include "Test_Ctrl_Lib_Internal.h"
#include <float.h>

/** @brief 从正式逆变换的 A、U 相结果读出正余弦，与独立角度路径逐点比较。 */
int Test_Phs_Coefficients(void)
{
    /* 两台电机，各扫一整周、两个时刻和正反向码差。 */
    for (int Np=4; Np<=5; ++Np) {
        for (int k=0; k<4096; ++k) {
            const float Now=k*(PE_TAU_F/4096);
            for (int Step=-20; Step<=20; ++Step) {
                const float Old=((k-Step+4096)%4096)*(PE_TAU_F/4096);
                float Delta=Now-Old;
                if (Delta>PE_PI_F) Delta-=PE_TAU_F;
                if (Delta< -PE_PI_F) Delta+=PE_TAU_F;
                for (int Time=-50; Time<=150; Time+=200) {
                    const float Y=Ang_Wrap(Now*Np)+Delta/(100*1e-6f)*Np*(Time*1e-6f);
                    const float A[2]={Ang_Wrap(Y),Ang_Wrap(Y-PE_PI_DIV_6_F)};
                    /* 两组绕组均取单位 d 或负单位 q，A、U 相直接给出余弦或正弦。 */
                    const Struct_Axes D={{1,0,0,0}}, Neg_Q={{0,-1,0,0}};
                    Struct_Phs Shared_Cos, Shared_Sin, Independent_Cos, Independent_Sin;
                    CHECK(Axes_To_Phs_Prepared(&D,A,true,&Shared_Cos));
                    CHECK(Axes_To_Phs_Prepared(&Neg_Q,A,true,&Shared_Sin));
                    CHECK(Axes_To_Phs_Prepared(&D,A,false,&Independent_Cos));
                    CHECK(Axes_To_Phs_Prepared(&Neg_Q,A,false,&Independent_Sin));
                    CHECK(Shared_Cos.X[0]==cosf(A[0]) && Shared_Sin.X[0]==sinf(A[0]));
                    CHECK(Independent_Cos.X[3]==cosf(A[1]) && Independent_Sin.X[3]==sinf(A[1]));
                    CHECK(fabsf(Shared_Cos.X[3]-Independent_Cos.X[3])<=1e-6f);
                    CHECK(fabsf(Shared_Sin.X[3]-Independent_Sin.X[3])<=1e-6f);
                }
            }
        }
    }
    return 0;
}

/**
 * @brief 检查内部变换入口的数值与边界行为。
 *
 * 参考相轴直接投影。逆变换另给四轴输入，避免正逆两个错误互相抵消。
 */
static int Test_Internal_Transform(void)
{
    const double PI = acos(-1.0);
    const Struct_Axes Axes = {{-1,3,-2,1}};
    for (int Shared=0; Shared<=1; ++Shared) for (int k=0; k<16; ++k) {
        const double A=k*PI/8, B=Shared ? A-PI/6 : A+0.37;
        const float Ang[2]={(float)A,(float)(B<0 ? B+2*PI : B)};
        Struct_Phs Phs, Actual;
        Struct_Axes Fbk;
        for (int N=0; N<6; ++N) {
            const double X=(N<3 ? A : B)-(N%3)*2*PI/3;
            Phs.X[N]=(float)((N<3 ? 1 : -3)*cos(X)-(N<3 ? 2 : 4)*sin(X));
        }
        CHECK(Phs_To_Axes_Prepared(&Phs,Ang,Shared!=0,&Fbk));
        for (int i=0; i<4; ++i) CHECK(NEAR(Fbk.X[i],Axes.X[i]));
        CHECK(Axes_To_Phs_Prepared(&Axes,Ang,Shared!=0,&Actual));
        for (int N=0; N<6; ++N) CHECK(NEAR(Actual.X[N],Phs.X[N]));
    }
    /* 仅用有限输入，分别使共模和差模的 d、q 加减法溢出。 */
    for (int i=0; i<4; ++i) {
        Struct_Dq Pair[2]={{0}};
        const float Second=i<2 ? FLT_MAX : -FLT_MAX;
        if (i%2) { Pair[0].Qx=FLT_MAX; Pair[1].Qx=Second; }
        else { Pair[0].Dx=FLT_MAX; Pair[1].Dx=Second; }
        Struct_Axes Keep=Axes;
        CHECK(!TransCmdm(Pair,&Keep));
        for (int j=0;j<4;++j) CHECK(Keep.X[j]==Axes.X[j]);
        Struct_Axes Wide={{0}};
        Wide.X[i%2]=FLT_MAX;
        Wide.X[2+i%2]=-Second;
        const float Zero[2]={0};
        Struct_Phs Old={{1,2,3,4,5,6}};
        CHECK(!Axes_To_Phs_Prepared(&Wide,Zero,false,&Old));
        for (int j=0;j<6;++j) CHECK(Old.X[j]==j+1);
    }
    return 0;
}

/** @brief 用带负 30° 绕组偏移的六相输入核对共模交轴幅值，再检查任一角越界时输出保持。 */
int Test_Transform(void)
{
    CHECK(!Test_Internal_Transform());
    const float Ang[2] = {0,-PE_PI_F/6};
    Struct_Phs Phs_In = {{0,1.7320508f,-1.7320508f,1,1,-2}}, Back;
    Struct_Axes Axes_Out;
    CHECK(Phs_To_Axes(&Phs_In,Ang,&Axes_Out) && Axes_To_Phs(&Axes_Out,Ang,&Back));
    for (int N = 0; N < 4; ++N) CHECK(NEAR(Axes_Out.X[N],N==1?2:0));
    for (int N = 0; N < 6; ++N) CHECK(NEAR(Back.X[N],Phs_In.X[N]));
    /* 外部角度仍需归一化，任一角失效不得写一半。 */
    const float Turns = 128.0f*PE_TAU_F;
    const float Edges[] = {-PE_TAU_F/4,PE_TAU_F,-Turns,Turns,
                           nextafterf(Turns,INFINITY),nextafterf(-Turns,-INFINITY),NAN,INFINITY};
    for (int k=0;k<8;++k) {
        const float A[2] = {0,Edges[k]};
        Struct_Axes Axes = {{5,6,7,8}};
        Struct_Phs Phs = {{9,8,7,6,5,4}};
        CHECK(Phs_To_Axes(&Phs_In,A,&Axes)==(k<4));
        CHECK(Axes_To_Phs(&Axes_Out,A,&Phs)==(k<4));
        if (k<4) {
            CHECK(NEAR(Phs.X[3],k ? 0 : 2) && NEAR(Phs.X[4],k ? 1.7320508 : -1));
            CHECK(NEAR(Axes.X[0],k ? 0.5 : -0.8660254));
        } else {
            for (int j=0;j<4;++j) CHECK(Axes.X[j]==5+j);
            for (int j=0;j<6;++j) CHECK(Phs.X[j]==9-j);
        }
    }
    for (int k = 0; k < 17; ++k) {
        const float A[2] = {k*PE_PI_F/8,k*PE_PI_F/8-PE_PI_F/6};
        for (int N = 0; N < 6; ++N) {
            const double Theta = A[N/3] - (N%3)*2.094395102393195;
            Phs_In.X[N] = (float)((N<3?1:-3)*cos(Theta) - (N<3?2:4)*sin(Theta));
        }
        CHECK(Phs_To_Axes(&Phs_In,A,&Axes_Out) && Axes_To_Phs(&Axes_Out,A,&Back));
        CHECK(NEAR(Axes_Out.X[0],-1) && NEAR(Axes_Out.X[1],3) && NEAR(Axes_Out.X[2],-2) && NEAR(Axes_Out.X[3],1));
        for (int N = 0; N < 6; ++N) CHECK(NEAR(Back.X[N],Phs_In.X[N]));
    }
    /* 两桥零角同输入，独立按单精度倒数及乘积分别舍入。 */
    const float Zero[2] = {0,0};
    Phs_In = (Struct_Phs){{2,1,-2,2,1,-2}};
    CHECK(Phs_To_Axes(&Phs_In,Zero,&Axes_Out));
    CHECK(Axes_Out.X[PE_MD] == 1.6666667461395264f && Axes_Out.X[PE_MQ] == 1.7320507764816284f);
    CHECK(Axes_Out.X[PE_DD] == 0 && Axes_Out.X[PE_DQ] == 0);
    Struct_Dq Cur[2] = {{-3,4},{1,2}};
    CHECK(TransCmdm(Cur,&Axes_Out) && Axes_Out.X[0]==-1 && Axes_Out.X[1]==3 && Axes_Out.X[2]==2 && Axes_Out.X[3]==-1);
    CHECK(!TransCmdm(NULL,&Axes_Out) && !TransCmdm(Cur,NULL));
    CHECK(!iTransCmdm(NULL,Cur) && !iTransCmdm(&Axes_Out,NULL));
    const Struct_Axes Invalid={{NAN,0,0,0}};
    CHECK(!iTransCmdm(&Invalid,Cur) && Cur[0].Dx==-3 && Cur[1].Qx==2);
    CHECK(!Phs_To_Axes(NULL,Ang,&Axes_Out) && !Phs_To_Axes(&Phs_In,NULL,&Axes_Out) && !Phs_To_Axes(&Phs_In,Ang,NULL));
    CHECK(!Axes_To_Phs(NULL,Ang,&Back) && !Axes_To_Phs(&Axes_Out,NULL,&Back) && !Axes_To_Phs(&Axes_Out,Ang,NULL));
    const float Bad_Ang[]={NAN,0};
    CHECK(!Phs_To_Axes(&Phs_In,Bad_Ang,&Axes_Out) && !Axes_To_Phs(&Axes_Out,Bad_Ang,&Back));
    CHECK(!Axes_To_Phs(&Invalid,Ang,&Back));
    /* 两个 dq 分量有限，旋转后的相电压可能溢出。 */
    const Struct_Axes High={{FLT_MAX,FLT_MAX,0,0}};
    const float Eighth[]={PE_PI_F/4,0};
    const Struct_Phs Keep=Back;
    CHECK(!Axes_To_Phs(&High,Eighth,&Back) && !memcmp(&Back,&Keep,sizeof Keep));
    Phs_In.X[5] = NAN;
    CHECK(!Phs_To_Axes(&Phs_In,Ang,&Axes_Out));
    return 0;
}
