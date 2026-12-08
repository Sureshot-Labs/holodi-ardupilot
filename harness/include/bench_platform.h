#ifndef BENCH_PLATFORM_H
#define BENCH_PLATFORM_H

/* 1 when bench_count_once() returns real instruction counts. */
extern const int bench_platform_counts;

void bench_platform_init(void);

#endif
