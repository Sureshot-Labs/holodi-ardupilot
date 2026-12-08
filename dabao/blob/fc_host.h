#ifndef FC_HOST_H
#define FC_HOST_H

#include <stdint.h>

/*
 * Interface between a benchmark blob and whatever runs it: the bare-metal
 * image on a Dabao (xous/fcbench.rs) or the QEMU twin (twin/twin_host.c).
 * The blob never touches hardware itself, so the same machine code runs in
 * both places and only the meaning of ticks() differs.
 */
struct fc_host {
    void (*putc)(uint32_t c);
    /* Free-running counter, wraps at 2^32. Dabao: TIMER0 ticks. Twin: minstret. */
    uint32_t (*ticks)(void);
    /* What one `ret` costs in ticks() units: 1 on the twin (exact instruction
     * counts), 0 on hardware (below the timer's resolution). */
    uint32_t empty_cost;
};

#define FC_BLOB_MAGIC 0x31424346u /* "FCB1" */

/* First bytes of every blob (blob_crt.S). */
struct fc_blob_header {
    uint32_t magic;
    uint32_t load_addr; /* address the blob was linked for */
    uint32_t load_size; /* bytes from load_addr that must be present there */
    uint32_t entry;     /* int entry(const struct fc_host *host) */
    char name[32];
};

#endif
