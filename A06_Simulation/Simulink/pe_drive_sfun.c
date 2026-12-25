/* SPDX-License-Identifier: Apache-2.0 */
#define S_FUNCTION_NAME pe_drive_sfun
#define S_FUNCTION_LEVEL 2
#include "simstruc.h"
#include "pe_replay.h"
#include <stdlib.h>

/* 每块独占状态。求解器重复求值只改候选，接受离散步后才推进正式状态。 */
typedef struct {
    PeDriveRte active, next;
    uint32_t event;
} PeBlock;

static void mdlInitializeSizes(SimStruct *S)
{
    ssSetNumSFcnParams(S,1);
    if (ssGetNumSFcnParams(S) != ssGetSFcnParamsCount(S)) return;
    ssSetSFcnParamTunable(S,0,0);
    if (!ssSetNumInputPorts(S,1)) return;
    ssSetInputPortWidth(S,0,PE_REPLAY_INPUTS);
    ssSetInputPortRequiredContiguous(S,0,1);
    ssSetInputPortDirectFeedThrough(S,0,1);
    if (!ssSetNumOutputPorts(S,1)) return;
    ssSetOutputPortWidth(S,0,PE_REPLAY_OUTPUTS);
    ssSetNumSampleTimes(S,1);
    ssSetNumPWork(S,1);
    ssSetNumDiscStates(S,0);
    ssSetNumContStates(S,0);
}

static void mdlInitializeSampleTimes(SimStruct *S)
{
    const PeDriveConfig config = ProductConfig_Default();
    ssSetSampleTime(S,0,config.period_us*1e-6);
    ssSetOffsetTime(S,0,0);
}

#define MDL_START
static void mdlStart(SimStruct *S)
{
    PeBlock *b = (PeBlock *)calloc(1,sizeof(PeBlock));
    if (!b) { ssSetErrorStatus(S,"PE allocation failed"); return; }
    ssSetPWorkValue(S,0,b);
    PeDriveConfig c = ProductConfig_Default();
    const double id = mxGetScalar(ssGetSFcnParam(S,0));
    if (id==1) c.motor = MTR_DTPPMSM_01;
    else if (id==2) c.motor = MTR_DTPPMSM_02;
    else { ssSetErrorStatus(S,"Invalid motor ID"); return; }
    if (pe_drive_init(&b->active,&c,1,0,1) != PE_OK)
        ssSetErrorStatus(S,"PE configuration failed");
}

static void mdlOutputs(SimStruct *S, int_T tid)
{
    PeBlock *b = (PeBlock *)ssGetPWorkValue(S,0);
    (void)tid;
    b->next = b->active;
    if (!pe_replay_step(&b->next,b->event,ssGetInputPortRealSignal(S,0),
                        ssGetOutputPortRealSignal(S,0)))
        ssSetErrorStatus(S,"PE input or step rejected");
}

#define MDL_UPDATE
static void mdlUpdate(SimStruct *S, int_T tid)
{
    PeBlock *b = (PeBlock *)ssGetPWorkValue(S,0);
    (void)tid;
    b->active = b->next;
    ++b->event;
}

static void mdlTerminate(SimStruct *S)
{
    free(ssGetPWorkValue(S,0));
    ssSetPWorkValue(S,0,NULL);
}

#include "simulink.c"
