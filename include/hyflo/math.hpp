// Small fixed-size linear algebra for planar estimation (no external deps).
#pragma once

#include <array>
#include <cmath>

namespace hyflo {

constexpr double kPi = 3.14159265358979323846;

// Wraps an angle to [-pi, pi).
inline double wrapAngle(double a) {
  if (a >= -kPi && a < kPi) return a;
  if (a >= kPi && a < 3.0 * kPi) return a - 2.0 * kPi;
  if (a < -kPi && a >= -3.0 * kPi) return a + 2.0 * kPi;
  a = std::fmod(a + kPi, 2.0 * kPi);
  if (a < 0.0) a += 2.0 * kPi;
  return a - kPi;
}

struct Vec2 {
  double x = 0.0, y = 0.0;
  Vec2() = default;
  Vec2(double x_, double y_) : x(x_), y(y_) {}
  Vec2 operator+(const Vec2& o) const { return {x + o.x, y + o.y}; }
  Vec2 operator-(const Vec2& o) const { return {x - o.x, y - o.y}; }
  Vec2 operator*(double s) const { return {x * s, y * s}; }
  Vec2& operator+=(const Vec2& o) { x += o.x; y += o.y; return *this; }
  double dot(const Vec2& o) const { return x * o.x + y * o.y; }
  double cross(const Vec2& o) const { return x * o.y - y * o.x; }
  double squaredNorm() const { return x * x + y * y; }
  double norm() const { return std::sqrt(squaredNorm()); }
};

struct Vec3 {
  std::array<double, 3> v{{0.0, 0.0, 0.0}};
  Vec3() = default;
  Vec3(double a, double b, double c) : v{{a, b, c}} {}
  double& operator[](int i) { return v[i]; }
  double operator[](int i) const { return v[i]; }
  Vec3 operator+(const Vec3& o) const { return {v[0] + o[0], v[1] + o[1], v[2] + o[2]}; }
  Vec3 operator-(const Vec3& o) const { return {v[0] - o[0], v[1] - o[1], v[2] - o[2]}; }
  Vec3 operator-() const { return {-v[0], -v[1], -v[2]}; }
  Vec3 operator*(double s) const { return {v[0] * s, v[1] * s, v[2] * s}; }
  Vec3& operator+=(const Vec3& o) { for (int i = 0; i < 3; ++i) v[i] += o[i]; return *this; }
  double dot(const Vec3& o) const { return v[0] * o[0] + v[1] * o[1] + v[2] * o[2]; }
  double norm() const { return std::sqrt(dot(*this)); }
};

// Row-major 3x3 matrix.
struct Mat3 {
  std::array<double, 9> m{{0, 0, 0, 0, 0, 0, 0, 0, 0}};

  static Mat3 zero() { return Mat3(); }
  static Mat3 identity() { return diag(1.0, 1.0, 1.0); }
  static Mat3 diag(double a, double b, double c) {
    Mat3 r;
    r(0, 0) = a; r(1, 1) = b; r(2, 2) = c;
    return r;
  }

  double& operator()(int r, int c) { return m[r * 3 + c]; }
  double operator()(int r, int c) const { return m[r * 3 + c]; }

  Mat3 operator+(const Mat3& o) const { Mat3 r; for (int i = 0; i < 9; ++i) r.m[i] = m[i] + o.m[i]; return r; }
  Mat3 operator-(const Mat3& o) const { Mat3 r; for (int i = 0; i < 9; ++i) r.m[i] = m[i] - o.m[i]; return r; }
  Mat3 operator*(double s) const { Mat3 r; for (int i = 0; i < 9; ++i) r.m[i] = m[i] * s; return r; }
  Mat3& operator+=(const Mat3& o) { for (int i = 0; i < 9; ++i) m[i] += o.m[i]; return *this; }

  Mat3 operator*(const Mat3& o) const {
    Mat3 r;
    for (int i = 0; i < 3; ++i)
      for (int j = 0; j < 3; ++j) {
        double s = 0.0;
        for (int k = 0; k < 3; ++k) s += (*this)(i, k) * o(k, j);
        r(i, j) = s;
      }
    return r;
  }
  Vec3 operator*(const Vec3& x) const {
    Vec3 r;
    for (int i = 0; i < 3; ++i) r[i] = (*this)(i, 0) * x[0] + (*this)(i, 1) * x[1] + (*this)(i, 2) * x[2];
    return r;
  }
  Mat3 transpose() const {
    Mat3 r;
    for (int i = 0; i < 3; ++i)
      for (int j = 0; j < 3; ++j) r(i, j) = (*this)(j, i);
    return r;
  }
  double trace() const { return m[0] + m[4] + m[8]; }
  double determinant() const {
    const Mat3& a = *this;
    return a(0, 0) * (a(1, 1) * a(2, 2) - a(1, 2) * a(2, 1)) -
           a(0, 1) * (a(1, 0) * a(2, 2) - a(1, 2) * a(2, 0)) +
           a(0, 2) * (a(1, 0) * a(2, 1) - a(1, 1) * a(2, 0));
  }
};

inline Mat3 outer(const Vec3& a, const Vec3& b) {
  Mat3 r;
  for (int i = 0; i < 3; ++i)
    for (int j = 0; j < 3; ++j) r(i, j) = a[i] * b[j];
  return r;
}

// Accumulates w * a * a^T into H (symmetric rank-one update).
inline void addOuter(Mat3* H, const Vec3& a, double w) {
  for (int i = 0; i < 3; ++i)
    for (int j = 0; j < 3; ++j) (*H)(i, j) += w * a[i] * a[j];
}

// General 3x3 inverse by cofactors. Returns false when (near) singular.
inline bool inverse(const Mat3& a, Mat3* out) {
  const double det = a.determinant();
  const double scale = std::fabs(a(0, 0)) + std::fabs(a(1, 1)) + std::fabs(a(2, 2)) + 1e-300;
  if (!(std::fabs(det) > 1e-18 * scale * scale * scale)) return false;
  Mat3 r;
  r(0, 0) = (a(1, 1) * a(2, 2) - a(1, 2) * a(2, 1)) / det;
  r(0, 1) = (a(0, 2) * a(2, 1) - a(0, 1) * a(2, 2)) / det;
  r(0, 2) = (a(0, 1) * a(1, 2) - a(0, 2) * a(1, 1)) / det;
  r(1, 0) = (a(1, 2) * a(2, 0) - a(1, 0) * a(2, 2)) / det;
  r(1, 1) = (a(0, 0) * a(2, 2) - a(0, 2) * a(2, 0)) / det;
  r(1, 2) = (a(0, 2) * a(1, 0) - a(0, 0) * a(1, 2)) / det;
  r(2, 0) = (a(1, 0) * a(2, 1) - a(1, 1) * a(2, 0)) / det;
  r(2, 1) = (a(0, 1) * a(2, 0) - a(0, 0) * a(2, 1)) / det;
  r(2, 2) = (a(0, 0) * a(1, 1) - a(0, 1) * a(1, 0)) / det;
  *out = r;
  return true;
}

// Solves A x = b for symmetric positive definite A (Cholesky).
inline bool solveSPD(const Mat3& A, const Vec3& b, Vec3* x) {
  double L[3][3] = {{0, 0, 0}, {0, 0, 0}, {0, 0, 0}};
  for (int i = 0; i < 3; ++i) {
    for (int j = 0; j <= i; ++j) {
      double s = A(i, j);
      for (int k = 0; k < j; ++k) s -= L[i][k] * L[j][k];
      if (i == j) {
        if (!(s > 0.0)) return false;
        L[i][i] = std::sqrt(s);
      } else {
        L[i][j] = s / L[j][j];
      }
    }
  }
  double y[3];
  for (int i = 0; i < 3; ++i) {
    double s = b[i];
    for (int k = 0; k < i; ++k) s -= L[i][k] * y[k];
    y[i] = s / L[i][i];
  }
  for (int i = 2; i >= 0; --i) {
    double s = y[i];
    for (int k = i + 1; k < 3; ++k) s -= L[k][i] * (*x)[k];
    (*x)[i] = s / L[i][i];
  }
  return true;
}

// Symmetric 3x3 eigen-decomposition (cyclic Jacobi). Eigenvalues ascending;
// eigenvectors are the columns of *evec in the same order.
inline void eigenSymmetric(const Mat3& A, Vec3* eval, Mat3* evec) {
  Mat3 a = A;
  Mat3 v = Mat3::identity();
  for (int sweep = 0; sweep < 50; ++sweep) {
    const double off = a(0, 1) * a(0, 1) + a(0, 2) * a(0, 2) + a(1, 2) * a(1, 2);
    if (off < 1e-30 * (a(0, 0) * a(0, 0) + a(1, 1) * a(1, 1) + a(2, 2) * a(2, 2) + 1e-300)) break;
    for (int p = 0; p < 2; ++p) {
      for (int q = p + 1; q < 3; ++q) {
        if (std::fabs(a(p, q)) < 1e-300) continue;
        const double theta = (a(q, q) - a(p, p)) / (2.0 * a(p, q));
        const double t = (theta >= 0 ? 1.0 : -1.0) / (std::fabs(theta) + std::sqrt(theta * theta + 1.0));
        const double c = 1.0 / std::sqrt(t * t + 1.0);
        const double s = t * c;
        for (int k = 0; k < 3; ++k) {  // A <- A J
          const double akp = a(k, p), akq = a(k, q);
          a(k, p) = c * akp - s * akq;
          a(k, q) = s * akp + c * akq;
        }
        for (int k = 0; k < 3; ++k) {  // A <- J^T A
          const double apk = a(p, k), aqk = a(q, k);
          a(p, k) = c * apk - s * aqk;
          a(q, k) = s * apk + c * aqk;
        }
        for (int k = 0; k < 3; ++k) {
          const double vkp = v(k, p), vkq = v(k, q);
          v(k, p) = c * vkp - s * vkq;
          v(k, q) = s * vkp + c * vkq;
        }
      }
    }
  }
  int idx[3] = {0, 1, 2};
  for (int i = 0; i < 2; ++i)
    for (int j = i + 1; j < 3; ++j)
      if (a(idx[j], idx[j]) < a(idx[i], idx[i])) { const int t = idx[i]; idx[i] = idx[j]; idx[j] = t; }
  for (int i = 0; i < 3; ++i) {
    (*eval)[i] = a(idx[i], idx[i]);
    for (int k = 0; k < 3; ++k) (*evec)(k, i) = v(k, idx[i]);
  }
}

// Symmetric 2x2 [[a b][b c]]: eigenvalues l0 <= l1, unit eigenvector n0 of l0.
inline void eigenSymmetric2(double a, double b, double c, double* l0, double* l1, Vec2* n0) {
  const double tr = 0.5 * (a + c);
  const double d = std::sqrt(0.25 * (a - c) * (a - c) + b * b);
  *l0 = tr - d;
  *l1 = tr + d;
  Vec2 v;
  if (std::fabs(b) > 1e-15) {
    v = Vec2(*l0 - c, b);
  } else {
    v = (a <= c) ? Vec2(1.0, 0.0) : Vec2(0.0, 1.0);
  }
  const double n = v.norm();
  *n0 = (n > 0.0) ? v * (1.0 / n) : Vec2(1.0, 0.0);
}

}  // namespace hyflo
