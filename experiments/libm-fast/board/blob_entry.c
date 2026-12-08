/* Entry of the hash-run blob (README.md in this directory). This file always
 * executes in place from RRAM; in the `ram` build the loops of blob_main.c
 * and the eight functions have just been copied to SRAM by the start-up code
 * (dabao/blob/blob_crt.S), which is why the instruction cache is cleared
 * before the first jump there: it may hold lines of whatever ran from the
 * same addresses before. */
#include "fc_host.h"

int blob_main(const struct fc_host *caller);
int libmhash_run(const struct fc_host *caller);

const char blob_name[32] __attribute__((section(".blob_name"), used)) = BLOB_NAME;

int blob_main(const struct fc_host *caller)
{
    /* fence.i, spelled out: the build's -march has no Zifencei. */
    __asm__ volatile(".word 0x0000100f");
    return libmhash_run(caller);
}
