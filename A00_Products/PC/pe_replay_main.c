/* SPDX-License-Identifier: Apache-2.0 */
#include "pe_replay.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <ctype.h>
#include <errno.h>

int main(int argc, char **argv)
{
    if (argc != 2) return 2;
    PeDriveConfig config = ProductConfig_Default();
    if (!strcmp(argv[1],"1")) config.motor = MTR_DTPPMSM_01;
    else if (!strcmp(argv[1],"2")) config.motor = MTR_DTPPMSM_02;
    else return 2;
    PeDriveRte r;
    if (pe_drive_init(&r,&config,1,0,1) != PE_OK) return 3;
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
        if (!pe_replay_step(&r,k++,u,y)) return 5;
        for (int i = 0; i < PE_REPLAY_OUTPUTS; ++i) printf("%s%.17g",i ? "," : "",y[i]);
        putchar('\n');
    }
    return !k || !feof(stdin) || ferror(stdout);
}
