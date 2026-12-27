/* SPDX-License-Identifier: Apache-2.0 */
#include "Test_Intf.h"
#include "Loop_Ctrl.h"
#include <float.h>

int Test_Case_Step(const char *Case_Name)
{
    if (strcmp(Case_Name, "adapter") != 0) return 2;
    PeAsw a;
    PeOutput o;
    PeLoop b = {0};
    PeConfig c = {1,0.25f,-3,3};
    CHECK(pe_asw_init(&a,&c)==PE_OK);
    for (int k=0; k<12; ++k) {
        const PeSample in = {k<5?2.0f:-1.0f,0,true,k!=8,k==6,k==8};
        const PeOutput direct = pe_loop_step(&b,&c,in);
        CHECK(pe_asw_fast_step(&a,&in,&o)==PE_OK);
        CHECK(o.mode==direct.mode && o.command==direct.command);
        CHECK(a.loop.integral==b.integral && a.loop.fault_latched==b.fault_latched);
    }
    CHECK(pe_asw_fast_step(NULL,NULL,&o)==PE_INVALID && o.mode==PE_DISABLED);
    CHECK(pe_asw_fast_step(&a,NULL,NULL)==PE_INVALID);
    CHECK(pe_asw_fast_step(&a,NULL,&o)==PE_INVALID && o.command==0);
    PeSample sample = {.valid=true,.enable=true,.reference=FLT_MAX,.feedback=-FLT_MAX};
    CHECK(pe_asw_fast_step(&a,&sample,&o)==PE_OK && o.mode==PE_FAULT && o.command==0);
    CHECK(pe_asw_init(NULL,&c)==PE_INVALID && pe_asw_init(&a,NULL)==PE_INVALID);
    const PeConfig bad[] = {{NAN,1,-1,1},{1,NAN,-1,1},{1,-1,-1,1},
                            {1,1,NAN,1},{1,1,-1,NAN},{1,1,1,1}};
    for (unsigned i=0;i<sizeof bad/sizeof *bad;++i)
        CHECK(pe_asw_init(&a,&bad[i])==PE_INVALID && !a.initialized);
    c.kp = -1;
    CHECK(pe_asw_init(&a,&c)==PE_INVALID);
    CHECK(pe_asw_fast_step(&a,NULL,&o)==PE_INVALID && o.mode==PE_DISABLED);
    return 0;
}
