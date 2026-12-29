/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file Ref_SFun.c
 * @brief 单回路参考模型的 Simulink S-Function 回调。
 *
 * X[0] 为绕组电流（A）或 Buck 输出电压（V），X[1] 仅 Buck 保存电感电流（A），绕组时置零。
 * X[2] 为 PI 积分，绕组用 V，Buck 用占空比。输出依次为给定、拍初反馈和本拍命令。
 */

#define S_FUNCTION_NAME Ref_SFun
#define S_FUNCTION_LEVEL 2
#include "simstruc.h"
#include "Loop_Ctrl.h"
#include "Loop_Plant.h"

/** @brief 读取对象选择参数，非零选择 Buck，零选择绕组。 */
static int Buck_Selected(SimStruct *S)
{
    return mxGetScalar(ssGetSFcnParam(S,0)) != 0;
}

/**
 * @brief 声明参数、输入输出端口、离散状态和候选工作区尺寸。
 *
 * @param[in,out]  S  当前 S-Function 实例
 */
static void mdlInitializeSizes(SimStruct *S)
{
    ssSetNumSFcnParams(S,1);
    if (ssGetNumSFcnParams(S) != ssGetSFcnParamsCount(S)) return;
    ssSetSFcnParamTunable(S,0,0);
    if (!ssSetNumInputPorts(S,1)) return;
    ssSetInputPortWidth(S,0,1);
    ssSetInputPortDirectFeedThrough(S,0,1);
    ssSetInputPortRequiredContiguous(S,0,1);
    if (!ssSetNumOutputPorts(S,1)) return;
    ssSetOutputPortWidth(S,0,3);
    ssSetNumSampleTimes(S,1);
    ssSetNumDiscStates(S,3);
    ssSetNumContStates(S,0);
    ssSetNumRWork(S,3);
}

/**
 * @brief 设置 Buck 的 20 μs 或绕组的 100 μs 离散周期。
 *
 * @param[in,out]  S  当前 S-Function 实例
 */
static void mdlInitializeSampleTimes(SimStruct *S)
{
    ssSetSampleTime(S,0,Buck_Selected(S) ? 20e-6 : 100e-6);
    ssSetOffsetTime(S,0,0);
}

#define MDL_INITIALIZE_CONDITIONS
/**
 * @brief 将对象和 PI 的三个离散状态清零。
 *
 * @param[in,out]  S  当前 S-Function 实例
 */
static void mdlInitializeConditions(SimStruct *S)
{
    for (int i = 0; i < 3; ++i) ssGetRealDiscStates(S)[i] = 0;
}

/**
 * @brief 按拍初状态计算输出，将对象与积分的下一拍候选写入工作区。
 *
 * 同一采样时刻可以反复计算输出。此处只覆盖候选，离散状态仅由 mdlUpdate 提交一次。
 *
 * @param[in,out]  S    当前 S-Function 实例
 * @param[in]      Tid  Simulink 任务编号，单速率回调中未使用
 */
static void mdlOutputs(SimStruct *S, int_T Tid)
{
    const real_T *X = ssGetRealDiscStates(S);
    real_T *Next = ssGetRWork(S);
    real_T *Y = ssGetOutputPortRealSignal(S,0);
    const float Period = (float)ssGetSampleTime(S,0);
    const float Ref = (float)ssGetInputPortRealSignal(S,0)[0];
    const Struct_Sample In = {Ref,(float)X[0],true,true,false,false};
    const int Buck = Buck_Selected(S);
    const Struct_Loop_Cfg Cfg = Buck ? (Struct_Loop_Cfg){0.015f,6.0f*Period,0,1} :
                                (Struct_Loop_Cfg){2.4f,480.0f*Period,-12,12};
    Struct_Loop_Ctrl ASW;
    Struct_Loop_Out Out;
    (void)Tid;
    if (Loop_Ctrl_Init(&ASW,&Cfg) != PE_OK) {
        ssSetErrorStatus(S,"Invalid configuration");
        return;
    }
    ASW.Loop.Integral = (float)X[2];
    if (Loop_Ctrl_Step(&ASW,&In,&Out) != PE_OK || Out.e_Mode != PE_RUNNING) {
        ssSetErrorStatus(S,"Invalid reference loop output");
        return;
    }
    Y[0] = Ref;
    Y[1] = X[0];
    Y[2] = Out.Cmd;
    Next[2] = ASW.Loop.Integral;
    if (Buck) {
        Struct_Buck Plant;
        Plant.Out_Volt = (float)X[0];
        Plant.Inductor_Cur = (float)X[1];
        Buck_Plant_Step(&Plant,Out.Cmd,Period);
        Next[0] = Plant.Out_Volt;
        Next[1] = Plant.Inductor_Cur;
    } else {
        Struct_Wdg Plant = {(float)X[0]};
        Wdg_Plant_Step(&Plant,Out.Cmd,Period);
        Next[0] = Plant.Cur;
        Next[1] = 0;
    }
}

#define MDL_UPDATE
/**
 * @brief 把本拍工作区的三个候选值提交为离散状态。
 *
 * @param[in,out]  S    当前 S-Function 实例
 * @param[in]      Tid  Simulink 任务编号，单速率回调中未使用
 */
static void mdlUpdate(SimStruct *S, int_T Tid)
{
    (void)Tid;
    for (int i = 0; i < 3; ++i) ssGetRealDiscStates(S)[i] = ssGetRWork(S)[i];
}

/**
 * @brief 结束参考模型回调，所有工作区均由 Simulink 管理。
 *
 * @param[in]  S  当前 S-Function 实例
 */
static void mdlTerminate(SimStruct *S) { (void)S; }
#include "simulink.c"
