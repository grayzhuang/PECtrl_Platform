/* SPDX-License-Identifier: Apache-2.0 */
#include "Test_Common.h"
#include "Loop_Ctrl.h"

int main(void)
{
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
    c.kp = -1;
    CHECK(pe_asw_init(&a,&c)==PE_INVALID);
    CHECK(pe_asw_fast_step(&a,NULL,&o)==PE_INVALID && o.mode==PE_DISABLED);
    return 0;
}
