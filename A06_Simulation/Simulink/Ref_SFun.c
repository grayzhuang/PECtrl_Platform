/* SPDX-License-Identifier: Apache-2.0 */
#define S_FUNCTION_NAME pe_reference_sfun
#define S_FUNCTION_LEVEL 2
#include "simstruc.h"
#include "Loop_Ctrl.h"
#include "Loop_Plant.h"

static int is_buck(SimStruct *S)
{
    return mxGetScalar(ssGetSFcnParam(S,0)) != 0;
}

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

static void mdlInitializeSampleTimes(SimStruct *S)
{
    ssSetSampleTime(S,0,is_buck(S) ? 20e-6 : 100e-6);
    ssSetOffsetTime(S,0,0);
}

#define MDL_INITIALIZE_CONDITIONS
static void mdlInitializeConditions(SimStruct *S)
{
    for (int i = 0; i < 3; ++i) ssGetRealDiscStates(S)[i] = 0;
}

static void mdlOutputs(SimStruct *S, int_T tid)
{
    const real_T *x = ssGetRealDiscStates(S);
    real_T *next = ssGetRWork(S);
    real_T *y = ssGetOutputPortRealSignal(S,0);
    const float period = (float)ssGetSampleTime(S,0);
    const float ref = (float)ssGetInputPortRealSignal(S,0)[0];
    const PeSample in = {ref,(float)x[0],true,true,false,false};
    const int buck = is_buck(S);
    const PeConfig cfg = buck ? (PeConfig){0.015f,6.0f*period,0,1} :
                                (PeConfig){2.4f,480.0f*period,-12,12};
    PeAsw asw;
    PeOutput out;
    (void)tid;
    if (pe_asw_init(&asw,&cfg) != PE_OK) {
        ssSetErrorStatus(S,"Invalid configuration");
        return;
    }
    asw.loop.integral = (float)x[2];
    if (pe_asw_fast_step(&asw,&in,&out) != PE_OK || out.mode != PE_RUNNING) {
        ssSetErrorStatus(S,"Invalid reference loop output");
        return;
    }
    y[0] = ref;
    y[1] = x[0];
    y[2] = out.command;
    next[2] = asw.loop.integral;
    if (buck) {
        PeBuck plant;
        plant.output_v = (float)x[0];
        plant.inductor_a = (float)x[1];
        pe_buck_advance(&plant,out.command,period);
        next[0] = plant.output_v;
        next[1] = plant.inductor_a;
    } else {
        PeWinding plant = {(float)x[0]};
        pe_winding_advance(&plant,out.command,period);
        next[0] = plant.current_a;
        next[1] = 0;
    }
}

#define MDL_UPDATE
static void mdlUpdate(SimStruct *S, int_T tid)
{
    (void)tid;
    for (int i = 0; i < 3; ++i) ssGetRealDiscStates(S)[i] = ssGetRWork(S)[i];
}

static void mdlTerminate(SimStruct *S) { (void)S; }
#include "simulink.c"
