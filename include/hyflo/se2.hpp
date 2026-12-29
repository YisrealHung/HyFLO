// SE(2) rigid transforms with tangent ordering (v_x, v_y, omega).
#pragma once

#include "hyflo/math.hpp"

namespace hyflo {

struct SE2 {
  double x = 0.0, y = 0.0, theta = 0.0;

  SE2() = default;
  SE2(double x_, double y_, double theta_) : x(x_), y(y_), theta(wrapAngle(theta_)) {}

  Vec2 translation() const { return {x, y}; }
  Vec2 rotate(const Vec2& p) const {
    const double c = std::cos(theta), s = std::sin(theta);
    return {c * p.x - s * p.y, s * p.x + c * p.y};
  }
  Vec2 operator*(const Vec2& p) const { return rotate(p) + translation(); }
  SE2 operator*(const SE2& b) const {
    const Vec2 t = rotate(b.translation());
    return SE2(x + t.x, y + t.y, theta + b.theta);
  }
  SE2 inverse() const {
    const double c = std::cos(theta), s = std::sin(theta);
    return SE2(-(c * x + s * y), -(-s * x + c * y), -theta);
  }

  // Exponential map: tangent (v_x, v_y, omega) -> transform.
  static SE2 exp(const Vec3& xi) {
    const double w = xi[2];
    double A, B;  // sin(w)/w and (1-cos(w))/w
    coefficients(w, &A, &B);
    return SE2(A * xi[0] - B * xi[1], B * xi[0] + A * xi[1], w);
  }

  // Logarithm map: transform -> tangent (v_x, v_y, omega).
  Vec3 log() const {
    double A, B;
    coefficients(theta, &A, &B);
    const double det = A * A + B * B;
    return {(A * x + B * y) / det, (-B * x + A * y) / det, theta};
  }

  // Adjoint: exp(Ad(T) xi) = T exp(xi) T^-1.
  Mat3 adjoint() const {
    const double c = std::cos(theta), s = std::sin(theta);
    Mat3 a;
    a(0, 0) = c;  a(0, 1) = -s; a(0, 2) = y;
    a(1, 0) = s;  a(1, 1) = c;  a(1, 2) = -x;
    a(2, 2) = 1.0;
    return a;
  }

 private:
  static void coefficients(double w, double* A, double* B) {
    if (std::fabs(w) < 1e-5) {
      const double w2 = w * w;
      *A = 1.0 - w2 / 6.0;
      *B = 0.5 * w - w * w2 / 24.0;
    } else {
      *A = std::sin(w) / w;
      *B = (1.0 - std::cos(w)) / w;
    }
  }
};

// Covariance transport through a constant linear map: J * S * J^T.
inline Mat3 transformCovariance(const Mat3& J, const Mat3& S) { return J * S * J.transpose(); }

}  // namespace hyflo
