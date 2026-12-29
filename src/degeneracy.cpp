#include "hyflo/degeneracy.hpp"

#include <algorithm>

namespace hyflo {

DegeneracyResult analyzeDegeneracy(const Mat3& H_data, int n_corr, double L, double sigma,
                                   double lambda_deg) {
  DegeneracyResult r;
  if (n_corr <= 0) {
    r.degenerate = true;
    r.direction = Vec3(1.0, 0.0, 0.0);
    return r;
  }
  const double Ls = std::max(L, 1e-3);
  const Mat3 S = Mat3::diag(1.0, 1.0, 1.0 / Ls);
  Vec3 ev;
  Mat3 V;
  eigenSymmetric(S * H_data * S, &ev, &V);
  const double norm = sigma * sigma / n_corr;
  r.min_eigen = ev[0] * norm;
  r.direction = Vec3(V(0, 0), V(1, 0), V(2, 0));
  r.degenerate = r.min_eigen < lambda_deg;
  return r;
}

Mat3 inflateAlong(const Mat3& cov, const Vec3& dir_z, double L, double gamma) {
  const double Ls = std::max(L, 1e-3);
  const Mat3 Sinv = Mat3::diag(1.0, 1.0, Ls);  // z = S^-1 delta
  const Mat3 S = Mat3::diag(1.0, 1.0, 1.0 / Ls);
  const Mat3 cz = Sinv * cov * Sinv;
  const double var = dir_z.dot(cz * dir_z);
  const Mat3 cz2 = cz + outer(dir_z, dir_z) * ((gamma - 1.0) * var);
  return S * cz2 * S;
}

}  // namespace hyflo
