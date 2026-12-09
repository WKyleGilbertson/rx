#pragma once
#include <cstddef>
#include <vector>

struct RtkLambdaResult {
    bool   success = false;
    double d1      = 0.0; // Best squared Mahalanobis norm
    double d2      = 0.0; // Second-best squared Mahalanobis norm
    double ratio   = 0.0; // d2 / d1
    std::vector<double> z1; // Best integer ambiguity vector (original space)
    std::vector<double> z2; // Second-best integer ambiguity vector (original space)
};

class RtkLambda {
public:
    // Resolves integer ambiguities for float vector a_float (size n) and symmetric
    // positive-definite covariance Q_aa (size n*n, row-major).
    static bool resolve(const std::vector<double>& a_float,
                        const std::vector<double>& Q_aa,
                        RtkLambdaResult& out);

    // Computes Q = L^T * D * L factorization (L unit lower-triangular, row-major).
    static bool ld_factor(size_t n, const std::vector<double>& Q,
                          std::vector<double>& L, std::vector<double>& D);
};
