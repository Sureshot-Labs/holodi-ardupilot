// Accuracy of a predicted covariance matrix against a reference.
#pragma once

#include <stdint.h>

struct ErrorStats {
    uint32_t count;
    // |P_ij - R_ij| / sqrt(R_ii R_jj): error relative to the scale of the pair,
    // largest element per call.
    double max_scaled;
    double sum_scaled; // of the per-call maxima
    // |P_ii - R_ii| / R_ii, largest diagonal element per call.
    double max_diag;
    double sum_diag;
    // |P_ij - R_ij| / |R_ij| over elements with |R_ij| >= 1e-3 sqrt(R_ii R_jj).
    double max_rel;
    uint32_t not_symmetric; // calls whose P is not exactly symmetric
    uint32_t not_pd;        // calls whose P fails a Cholesky factorisation
};

// Adds one call: test against ref over states 0..n-1.
void stats_add(ErrorStats &stats, const float (*test)[24], const double (*ref)[24], int n);
// Cholesky in double over the states with a positive variance.
bool positive_definite(const float (*p)[24], int n);
// "name=<label> calls=.. scaled_max=.. scaled_mean=.. diag_max=.. diag_mean=.. rel_max=..
//  asym=.. not_pd=.." (values as %e text).
void stats_print(const char *prefix, const char *label, const ErrorStats &stats);
