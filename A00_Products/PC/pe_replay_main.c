/* SPDX-License-Identifier: Apache-2.0 */
#include "pe_isr_host.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <ctype.h>
#include <errno.h>
#include <math.h>

int main(int argc, char **argv)
{
    const bool raw = (argc == 13 || argc == 17) && !strcmp(argv[2],"--raw");
    const bool isr = raw || (argc == 7 && !strcmp(argv[2],"--isr"));
    if (argc != 2 && !isr) return 2;
    PeDriveConfig config = ProductConfig_Default();
    if (!strcmp(argv[1],"1")) config.motor = MTR_DTPPMSM_01;
    else if (!strcmp(argv[1],"2")) config.motor = MTR_DTPPMSM_02;
    else return 2;
    PeDriveRte r;
    PeTarget target;
    PeIsrOptions opt = {0};
    float diag[PE_DIAG_COUNT];
    uint32_t event[PE_EVT_COUNT];
    if (isr) {
        long values[4];
        for (int i = 0; i < 4; ++i) {
            char *end;
            errno = 0;
            const char *arg = argv[i+3];
            values[i] = strtol(arg, &end, 10);
            if (end == arg || *end || errno || values[i] < -1 ||
                (i < 2 && values[i] != 0 && values[i] != 1)) return 2;
        }
        opt = (PeIsrOptions){.speed_mode=values[0]!=0, .board_timing=values[1]!=0,
            .exit_trip_at=values[2], .overrun_at=values[3], .raw_io=raw};
        if (raw) {
            double *channel[] = {&opt.dc[0], &opt.dc[1], &opt.adc_miss_at,
                &opt.rdc_timeout_at, &opt.rdc_fault_at, &opt.bad_zero_at};
            for (int i = 0; i < 6; ++i) {
                char *end;
                errno = 0;
                const char *arg = argv[i+7];
                const double x = strtod(arg,&end);
                if (arg==end || *end || errno || !isfinite(x) ||
                    (i>=2 && (x < -1 || x != floor(x)))) return 2;
                *channel[i] = x;
            }
        }
        if (pe_target_init(&target,&config) != PE_OK) return 3;
        if (raw && argc == 17) {
            double adc[4];
            for (int i = 0; i < 4; ++i) {
                char *end;
                const char *arg = argv[i+13];
                errno = 0;
                adc[i] = strtod(arg, &end);
                if (end == arg || *end || errno) return 2;
            }
            if (!pe_isr_adc_start(&target, adc)) return 2;
        }
    } else if (pe_drive_init(&r,&config,1,0,1) != PE_OK) return 3;
    double u[PE_REPLAY_INPUTS], y[PE_REPLAY_OUTPUTS];
    uint32_t k = 0;
    char line[1024];
    while (fgets(line, sizeof line, stdin)) {
        if (!strchr(line,'\n') && !feof(stdin)) return 4;
        char *field = line;
        for (int i = 0; i < PE_REPLAY_INPUTS; ++i) {
            char *end;
            errno = 0;
            u[i] = strtod(field,&end);
            if (end == field || errno == ERANGE || (*end && !isspace((unsigned char)*end))) return 4;
            field = end;
        }
        while (isspace((unsigned char)*field)) ++field;
        if (*field) return 4;
        if (isr) {
            if (!pe_isr_host_step(&target,&opt,u,y,diag,event)) return 5;
        } else if (!pe_replay_step(&r,k,u,y)) return 5;
        ++k;
        for (int i = 0; i < PE_REPLAY_OUTPUTS; ++i) printf("%s%.17g",i ? "," : "",y[i]);
        if (isr) {
            for (int i = 0; i < PE_DIAG_COUNT; ++i) printf(",%.17g",diag[i]);
            for (int i = 0; i < PE_EVT_COUNT; ++i) printf(",%lu",(unsigned long)event[i]);
        }
        putchar('\n');
    }
    return !k || !feof(stdin) || ferror(stdout);
}
