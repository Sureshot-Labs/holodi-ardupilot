// Running statistics with a histogram, for the HAL tests' reports.
#pragma once

#include <stdint.h>
#include <stdio.h>

struct Stats {
    static const uint32_t BINS = 1024;

    // Bins of `bin_width` starting at `lowest`; values outside land in the end bins.
    Stats(int32_t lowest, uint32_t bin_width) : lowest(lowest), bin_width(bin_width) { reset(); }

    void reset()
    {
        n = 0;
        min = INT32_MAX;
        max = INT32_MIN;
        sum = 0;
        for (uint32_t &count : hist) {
            count = 0;
        }
    }

    void add(int32_t value)
    {
        n++;
        sum += value;
        if (value < min) {
            min = value;
        }
        if (value > max) {
            max = value;
        }
        const uint32_t bin = value < lowest ? 0 : uint32_t(value - lowest) / bin_width;
        hist[bin < BINS ? bin : BINS - 1]++;
    }

    // Upper edge of the bin below which `permille` of 1000 samples lie, so up
    // to one bin width above the true percentile, but never above the maximum.
    int32_t percentile(uint32_t permille) const
    {
        const uint64_t wanted = (uint64_t(n) * permille + 999u) / 1000u;
        uint64_t seen = 0;
        for (uint32_t bin = 0; bin < BINS - 1; bin++) {
            seen += hist[bin];
            if (seen >= wanted) {
                const int32_t edge = lowest + int32_t((bin + 1) * bin_width);
                return edge < max ? edge : max;
            }
        }
        return max;
    }

    // `<tag> <fields> n= min= mean= p50= p99= p999= max= bin=`, values in the
    // unit added; `bin` is the resolution of the percentiles.
    void print(const char *tag, const char *fields) const
    {
        const int64_t count = n != 0 ? n : 1;
        printf("%s %s n=%lu min=%ld mean=%ld p50=%ld p99=%ld p999=%ld max=%ld bin=%lu\n", tag,
               fields, (unsigned long)n, long(n != 0 ? min : 0), long(sum / count),
               long(n != 0 ? percentile(500) : 0), long(n != 0 ? percentile(990) : 0),
               long(n != 0 ? percentile(999) : 0), long(n != 0 ? max : 0),
               (unsigned long)bin_width);
    }

    int32_t lowest;
    uint32_t bin_width;
    uint32_t n;
    int32_t min;
    int32_t max;
    int64_t sum;
    uint32_t hist[BINS];
};
