// M5: degeneracy detection and covariance inflation (spec section 9).
#pragma once

#include "hyflo/math.hpp"

namespace hyflo {

struct DegeneracyResult {
  bool degenerate = false;
  double min_eigen = 0.0;  // smallest normalized eigenvalue
  Vec3 direction;          // unit eigenvector in z = (x, y, L*theta) space
};

// H_data is in information units (weights include 1/sigma^2); the eigenvalues
// are normalized per correspondence by multiplying with sigma^2 / n_corr.
DegeneracyResult analyzeDegeneracy(const Mat3& H_data, int n_corr, double L, double sigma,
                                   double lambda_deg);

// Multiplies the variance along `dir_z` (z-space unit vector) by gamma.
Mat3 inflateAlong(const Mat3& cov, const Vec3& dir_z, double L, double gamma);

}  // namespace hyflo
