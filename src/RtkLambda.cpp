#include "RtkLambda.hpp"
#include <algorithm>
#include <cmath>
#include <limits>

namespace {

constexpr int    MAX_SEARCH_LOOPS = 200000;
constexpr double MIN_DIAG_EPS     = 1e-12;

void gauss_reduce(size_t n, size_t i, size_t j,
                  std::vector<double>& L,
                  std::vector<double>& Z,
                  std::vector<double>& U) {
    const double mu = std::round(L[i * n + j]);
    if (mu == 0.0) return;
    for (size_t k = i; k < n; ++k) {
        L[k * n + j] -= mu * L[k * n + i];
    }
    for (size_t r = 0; r < n; ++r) {
        Z[r * n + j] -= mu * Z[r * n + i];
        U[r * n + i] += mu * U[r * n + j];
    }
}

void perm_swap(size_t n, size_t k, double delta,
               std::vector<double>& L,
               std::vector<double>& D,
               std::vector<double>& Z,
               std::vector<double>& U) {
    const double l_k1k = L[(k + 1) * n + k];
    const double eta   = D[k] / delta;
    const double lam   = (D[k + 1] * l_k1k) / delta;

    D[k]     = eta * D[k + 1];
    D[k + 1] = delta;

    for (size_t j = 0; j < k; ++j) {
        const double a0 = L[k * n + j];
        const double a1 = L[(k + 1) * n + j];
        L[k * n + j]       = a1 - l_k1k * a0;
        L[(k + 1) * n + j] = lam * a1 + eta * a0;
    }
    L[(k + 1) * n + k] = lam;

    for (size_t i = k + 2; i < n; ++i) {
        std::swap(L[i * n + k], L[i * n + (k + 1)]);
    }
    for (size_t r = 0; r < n; ++r) {
        std::swap(Z[r * n + k], Z[r * n + (k + 1)]);
        std::swap(U[r * n + k], U[r * n + (k + 1)]);
    }
}

void z_reduction(size_t n,
                 std::vector<double>& L,
                 std::vector<double>& D,
                 std::vector<double>& Z,
                 std::vector<double>& U) {
    if (n < 2) return;
    int k  = static_cast<int>(n) - 2;
    int k1 = static_cast<int>(n) - 2;
    int guard = 0;
    const int max_red = static_cast<int>(n * n * 64 + 256);

    while (k >= 0 && guard++ < max_red) {
        const size_t ku = static_cast<size_t>(k);
        if (k <= k1) {
            for (size_t j = ku + 1; j < n; ++j) {
                gauss_reduce(n, j, ku, L, Z, U);
            }
        }
        const double l_k1k = L[(ku + 1) * n + ku];
        const double delta = D[ku] + l_k1k * l_k1k * D[ku + 1];
        if (delta < D[ku + 1] * (1.0 - 1e-12)) {
            perm_swap(n, ku, delta, L, D, Z, U);
            k1 = k;
            k  = static_cast<int>(n) - 2;
        } else {
            --k;
        }
    }
}

bool schnorr_euchner_search(size_t n,
                            const std::vector<double>& L,
                            const std::vector<double>& D,
                            const std::vector<double>& zs,
                            std::vector<double>& best_z1,
                            std::vector<double>& best_z2,
                            double& best_d1,
                            double& best_d2) {
    std::vector<double> dist(n + 1, 0.0);
    std::vector<double> zb(n, 0.0);
    std::vector<double> z(n, 0.0);
    std::vector<double> step(n, 0.0);

    size_t k = n - 1;
    zb[k]   = zs[k];
    z[k]    = std::round(zb[k]);
    step[k] = (zb[k] >= z[k]) ? 1.0 : -1.0;

    double maxdist = std::numeric_limits<double>::infinity();
    best_d1 = maxdist;
    best_d2 = maxdist;
    int ncand = 0;

    for (int iter = 0; iter < MAX_SEARCH_LOOPS; ++iter) {
        const double y       = z[k] - zb[k];
        const double newdist = dist[k + 1] + (y * y) / D[k];

        if (newdist < maxdist) {
            if (k != 0) {
                dist[k] = newdist;
                --k;
                double cond = zs[k];
                for (size_t j = k + 1; j < n; ++j) {
                    cond -= L[j * n + k] * (z[j] - zb[j]);
                }
                zb[k]   = cond;
                z[k]    = std::round(zb[k]);
                step[k] = (zb[k] >= z[k]) ? 1.0 : -1.0;
            } else {
                if (newdist < best_d1) {
                    best_d2 = best_d1;
                    best_z2 = best_z1;
                    best_d1 = newdist;
                    best_z1 = z;
                } else if (newdist < best_d2) {
                    best_d2 = newdist;
                    best_z2 = z;
                }
                if (ncand < 2) ++ncand;
                if (ncand == 2) maxdist = best_d2;

                z[0] += step[0];
                step[0] = -step[0] - (step[0] > 0.0 ? 1.0 : -1.0);
            }
        } else {
            if (k == n - 1) break;
            ++k;
            z[k] += step[k];
            step[k] = -step[k] - (step[k] > 0.0 ? 1.0 : -1.0);
        }
    }
    return ncand == 2;
}

} // namespace

bool RtkLambda::ld_factor(size_t n, const std::vector<double>& Q,
                          std::vector<double>& L, std::vector<double>& D) {
    if (n == 0 || Q.size() != n * n) return false;
    std::vector<double> A(n * n, 0.0);
    for (size_t i = 0; i < n; ++i) {
        for (size_t j = 0; j < n; ++j) {
            A[i * n + j] = 0.5 * (Q[i * n + j] + Q[j * n + i]);
        }
    }
    L.assign(n * n, 0.0);
    D.assign(n, 0.0);

    for (size_t idx = n; idx-- > 0;) {
        const double diag = A[idx * n + idx];
        if (!std::isfinite(diag) || diag <= MIN_DIAG_EPS) return false;
        D[idx] = diag;
        L[idx * n + idx] = 1.0;
        for (size_t j = 0; j < idx; ++j) {
            L[idx * n + j] = A[idx * n + j] / diag;
        }
        for (size_t j = 0; j < idx; ++j) {
            const double a_ij = A[idx * n + j];
            for (size_t k = 0; k <= j; ++k) {
                A[j * n + k] -= a_ij * L[idx * n + k];
            }
        }
    }
    return true;
}

bool RtkLambda::resolve(const std::vector<double>& a_float,
                        const std::vector<double>& Q_aa,
                        RtkLambdaResult& out) {
    out = RtkLambdaResult{};
    const size_t n = a_float.size();
    if (n == 0 || Q_aa.size() != n * n) return false;

    std::vector<double> L, D;
    if (!ld_factor(n, Q_aa, L, D)) return false;

    // Z transforms a -> z = Z^T * a; U = Z^-T transforms z -> a = U * z.
    std::vector<double> Z(n * n, 0.0);
    std::vector<double> U(n * n, 0.0);
    for (size_t i = 0; i < n; ++i) {
        Z[i * n + i] = 1.0;
        U[i * n + i] = 1.0;
    }

    z_reduction(n, L, D, Z, U);

    // z_hat = Z^T * a_float
    std::vector<double> z_hat(n, 0.0);
    for (size_t j = 0; j < n; ++j) {
        double sum = 0.0;
        for (size_t i = 0; i < n; ++i) {
            sum += Z[i * n + j] * a_float[i];
        }
        z_hat[j] = sum;
    }

    std::vector<double> best_z1, best_z2;
    double d1 = 0.0, d2 = 0.0;
    if (!schnorr_euchner_search(n, L, D, z_hat, best_z1, best_z2, d1, d2)) {
        return false;
    }

    out.z1.assign(n, 0.0);
    out.z2.assign(n, 0.0);
    for (size_t i = 0; i < n; ++i) {
        double s1 = 0.0, s2 = 0.0;
        for (size_t j = 0; j < n; ++j) {
            s1 += U[i * n + j] * best_z1[j];
            s2 += U[i * n + j] * best_z2[j];
        }
        out.z1[i] = std::round(s1);
        out.z2[i] = std::round(s2);
    }

    out.d1      = d1;
    out.d2      = d2;
    out.ratio   = (d1 > 1e-15) ? (d2 / d1) : 999.9;
    out.success = true;
    return true;
}
