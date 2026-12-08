// Accuracy metrics for predicted covariance matrices (see cov_stats.h).

#include "cov_stats.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

namespace {

double work[24][24];

unsigned long hex_of(double value)
{
    const float narrow = float(value);
    uint32_t bits;
    memcpy(&bits, &narrow, sizeof bits);
    return (unsigned long)bits;
}

}

void stats_add(ErrorStats &stats, const float (*test)[24], const double (*ref)[24], int n)
{
    double scaled = 0.0;
    double diag = 0.0;
    double rel = 0.0;
    bool symmetric = true;
    for (int i = 0; i < n; i++) {
        for (int j = 0; j < n; j++) {
            const double scale = ref[i][i] > 0.0 && ref[j][j] > 0.0 ? sqrt(ref[i][i] * ref[j][j])
                                                                    : 0.0;
            const double error = fabs(double(test[i][j]) - ref[i][j]);
            if (scale > 0.0) {
                scaled = fmax(scaled, error / scale);
                if (fabs(ref[i][j]) >= 1e-3 * scale) {
                    rel = fmax(rel, error / fabs(ref[i][j]));
                }
            }
            if (test[i][j] != test[j][i]) {
                symmetric = false;
            }
        }
        if (ref[i][i] > 0.0) {
            diag = fmax(diag, fabs(double(test[i][i]) - ref[i][i]) / ref[i][i]);
        }
    }
    stats.count++;
    stats.max_scaled = fmax(stats.max_scaled, scaled);
    stats.sum_scaled += scaled;
    stats.max_diag = fmax(stats.max_diag, diag);
    stats.sum_diag += diag;
    stats.max_rel = fmax(stats.max_rel, rel);
    stats.not_symmetric += symmetric ? 0 : 1;
    stats.not_pd += positive_definite(test, n) ? 0 : 1;
}

bool positive_definite(const float (*p)[24], int n)
{
    int index[24];
    int m = 0;
    for (int i = 0; i < n; i++) {
        if (p[i][i] > 0.0f) {
            index[m++] = i;
        }
    }
    for (int i = 0; i < m; i++) {
        for (int j = 0; j < m; j++) {
            work[i][j] = p[index[i]][index[j]];
        }
    }
    for (int j = 0; j < m; j++) {
        double d = work[j][j];
        for (int k = 0; k < j; k++) {
            d -= work[j][k] * work[j][k];
        }
        if (!(d > 0.0)) {
            return false;
        }
        const double root = sqrt(d);
        work[j][j] = root;
        for (int i = j + 1; i < m; i++) {
            double s = work[i][j];
            for (int k = 0; k < j; k++) {
                s -= work[i][k] * work[j][k];
            }
            work[i][j] = s / root;
        }
    }
    return true;
}

void stats_print(const char *prefix, const char *label, const ErrorStats &stats)
{
    const double calls = stats.count > 0 ? double(stats.count) : 1.0;
    printf("%s name=%s calls=%lu scaled_max=0x%08lx scaled_mean=0x%08lx diag_max=0x%08lx "
           "diag_mean=0x%08lx rel_max=0x%08lx asym=%lu not_pd=%lu\n",
           prefix, label, (unsigned long)stats.count, hex_of(stats.max_scaled),
           hex_of(stats.sum_scaled / calls), hex_of(stats.max_diag),
           hex_of(stats.sum_diag / calls), hex_of(stats.max_rel),
           (unsigned long)stats.not_symmetric, (unsigned long)stats.not_pd);
}
