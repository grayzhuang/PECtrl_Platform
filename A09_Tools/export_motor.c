/* SPDX-License-Identifier: Apache-2.0 */
#include "ProductConfig.h"
#include <stdio.h>
#include <string.h>

/* 固定字段按单精度往返的 9 位有效数字输出。主机进程独占标准输出。 */
int main(int argc, char **argv)
{
    if (argc != 2) return 2;
    const MtrParam_t *r = NULL;
    const MtrId_t ids[] = {MTR_DTPPMSM_01, MTR_DTPPMSM_02};
    for (size_t i = 0; i < sizeof ids / sizeof ids[0]; ++i) {
        const MtrParam_t *candidate = MtrParam_Find(ids[i]);
        if (candidate && !strcmp(argv[1],candidate->name)) r = candidate;
    }
    PeDriveConfig config = ProductConfig_Default();
    PeDriveParam p;
    if (!r) return 2;
    config.motor = r->id;
    if (!AswParam_Build(&config,1,&p)) return 3;
    const bool modal = r->basis == MTR_MODAL;
    printf("{\n \"meta\":{\"motorId\":\"%s\",\"motorType\":\"DTPPMSM\",\"schemaVersion\":2,"
           "\"parameterVersion\":%u,\"snapshotType\":\"default\",\"sourceRevision\":\"%s\","
           "\"buildConfig\":\"PC-%u\"},\n",r->name,(unsigned)r->version,
           PE_PARAM_SOURCE,(unsigned)CFG_MOTOR);
    printf(" \"configuration\":{\"phaseCount\":6,\"windingCount\":2,\"windingShiftDeg\":%.9g,"
           "\"polePairs\":%u,\"periodUs\":%lu,\"busV\":[%.9g,%.9g]},\n",
           r->shift*180.0f/PE_PI_F,(unsigned)r->pairs,(unsigned long)config.period_us,
           config.bridge[0].dc,config.bridge[1].dc);
    printf(" \"electrical\":{\"Rs\":%.9g,\"Psif\":%.9g,",r->resistance,r->flux);
    if (modal) {
        printf("\"inductanceBasis\":\"modal\",\"LdMu\":%.9g,\"LqMu\":%.9g,"
               "\"LdDelta\":%.9g,\"LqDelta\":%.9g},\n",
               r->modal.x[0],r->modal.x[1],r->modal.x[2],r->modal.x[3]);
    } else {
        printf("\"inductanceBasis\":\"selfMutual\",\"LdSelf\":%.9g,\"LqSelf\":%.9g,"
               "\"Md\":%.9g,\"Mq\":%.9g},\n",r->self_d,r->self_q,r->mutual_d,r->mutual_q);
    }
    printf(" \"mechanical\":{\"J\":%.9g},\n",r->inertia);
    printf(" \"units\":{\"Rs\":\"Ohm\",\"Psif\":\"Wb\",\"J\":\"kg*m^2\",%s}\n}\n",
        modal ? "\"LdMu\":\"H\",\"LqMu\":\"H\",\"LdDelta\":\"H\",\"LqDelta\":\"H\"" :
                "\"LdSelf\":\"H\",\"LqSelf\":\"H\",\"Md\":\"H\",\"Mq\":\"H\"");
    return fflush(stdout) != 0 || ferror(stdout);
}
