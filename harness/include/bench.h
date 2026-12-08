#ifndef BENCH_H
#define BENCH_H

#include <stdint.h>

/* Largest `iters` accepted by bench_measure(). */
#define BENCH_MAX_ITERS 1024u

/* A measured function. `iter` runs 0..iters-1 so the function can pick
 * a different input per call (soft-float cost is data dependent). */
typedef void (*bench_fn)(uint32_t iter);

/* Retired-instruction counter (minstret) on rv32; always 0 on the host. */
uint64_t bench_instret(void);

/* Instructions executed by one call fn(iter), counted from the first
 * instruction of fn through its final `ret` inclusive. 0 on the host. */
uint32_t bench_count_once(bench_fn fn, uint32_t iter);

/* Calls fn(0..iters-1) and, on rv32, prints
 *   BENCH name=<name> iters=<n> insn_min=<a> insn_med=<b> insn_max=<c>
 * insn_med is the element at index iters/2 of the sorted samples. */
void bench_measure(const char *name, bench_fn fn, uint32_t iters);

#define BENCH(fn, iters) bench_measure(#fn, (fn), (iters))

/* Result lines, identical in format on rv32 and host:
 *   OUT name=<name> idx=<i> bits=0x<hex> dec=<decimal> */
void bench_out_f32(const char *name, uint32_t idx, float value);
void bench_out_f64(const char *name, uint32_t idx, double value);
void bench_out_i32(const char *name, uint32_t idx, int32_t value);

/* Entry point every benchmark directory must define exactly once. */
void bench_main(void);

#endif
