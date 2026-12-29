#include "hyflo/degeneracy.hpp"
#include "hyflo/local_map.hpp"
#include "hyflo/se2.hpp"
#include "test_framework.hpp"

using namespace hyflo;

HYFLO_TEST(se2_exp_log_roundtrip) {
  const Vec3 cases[] = {{0.3, -0.2, 0.0},   {0.3, -0.2, 1e-7},  {1.0, 2.0, 0.7},
                        {-0.5, 0.1, -2.9}, {0.2, 0.4, 3.1},    {0.0, 0.0, -3.14}};
  for (const Vec3& xi : cases) {
    const Vec3 back = SE2::exp(xi).log();
    CHECK_NEAR(back[0], xi[0], 1e-9);
    CHECK_NEAR(back[1], xi[1], 1e-9);
    CHECK_NEAR(back[2], xi[2], 1e-12);
  }
}

HYFLO_TEST(se2_compose_inverse) {
  const SE2 a(1.0, -2.0, 0.5), b(-0.3, 0.7, -2.0);
  const SE2 i = a * a.inverse();
  CHECK_NEAR(i.x, 0.0, 1e-12);
  CHECK_NEAR(i.y, 0.0, 1e-12);
  CHECK_NEAR(i.theta, 0.0, 1e-12);
  const Vec2 p(0.4, 1.1);
  const Vec2 q1 = (a * b) * p, q2 = a * (b * p);
  CHECK_NEAR(q1.x, q2.x, 1e-12);
  CHECK_NEAR(q1.y, q2.y, 1e-12);
  // Angle wrap at +-pi.
  const SE2 c = SE2(0, 0, 3.0) * SE2(0, 0, 0.5);
  CHECK_NEAR(c.theta, 3.5 - 2.0 * kPi, 1e-12);
}

HYFLO_TEST(se2_adjoint_identity) {
  const SE2 T(0.7, -1.3, 2.2);
  const Vec3 xi(0.2, -0.1, 0.4);
  const SE2 lhs = T * SE2::exp(xi) * T.inverse();
  const SE2 rhs = SE2::exp(T.adjoint() * xi);
  CHECK_NEAR(lhs.x, rhs.x, 1e-12);
  CHECK_NEAR(lhs.y, rhs.y, 1e-12);
  CHECK_NEAR(lhs.theta, rhs.theta, 1e-12);
}

HYFLO_TEST(linear_algebra) {
  Mat3 A;
  const double v[9] = {4, 1, 0.5, 1, 3, 0.2, 0.5, 0.2, 2};
  for (int i = 0; i < 9; ++i) A.m[i] = v[i];
  Vec3 ev;
  Mat3 V;
  eigenSymmetric(A, &ev, &V);
  CHECK(ev[0] <= ev[1] && ev[1] <= ev[2]);
  const Mat3 R = V * Mat3::diag(ev[0], ev[1], ev[2]) * V.transpose();
  for (int i = 0; i < 9; ++i) CHECK_NEAR(R.m[i], A.m[i], 1e-10);
  Vec3 x;
  CHECK(solveSPD(A, Vec3(1, 2, 3), &x));
  const Vec3 b = A * x;
  CHECK_NEAR(b[0], 1, 1e-12);
  CHECK_NEAR(b[1], 2, 1e-12);
  CHECK_NEAR(b[2], 3, 1e-12);
  Mat3 Ai;
  CHECK(inverse(A, &Ai));
  const Mat3 I = A * Ai;
  CHECK_NEAR(I(0, 0), 1, 1e-12);
  CHECK_NEAR(I(1, 2), 0, 1e-12);
}

HYFLO_TEST(local_map_basics) {
  LocalMap map(0.1, 3);
  std::vector<Vec2> pts;
  for (int i = 0; i < 100; ++i) pts.push_back(Vec2(0.01 * i, 0.0));  // a 1 m line along x
  map.insert(pts);
  CHECK(map.numPoints() <= 30);  // 10 voxels, 3 points each
  Vec2 q;
  uint64_t id;
  CHECK(map.nearest(Vec2(0.5, 0.05), 0.2, &q, &id));
  CHECK_NEAR(q.y, 0.0, 1e-12);
  CHECK(!map.nearest(Vec2(0.5, 0.5), 0.2, &q, &id));
  Vec2 n;
  CHECK(map.lineNormal(Vec2(0.5, 0.0), 0.15, 4, 0.1, &n));
  CHECK_NEAR(std::fabs(n.y), 1.0, 1e-9);
  map.removeFar(Vec2(0, 0), 0.35);
  CHECK(map.numPoints() <= 12);
}

HYFLO_TEST(degeneracy_inflation) {
  // Information only along y and theta: x is degenerate.
  const Mat3 H = Mat3::diag(1e-6, 1e4, 1e4);
  const DegeneracyResult d = analyzeDegeneracy(H, 100, 2.0, 0.02, 0.02);
  CHECK(d.degenerate);
  CHECK(std::fabs(d.direction[0]) > 0.99);
  const Mat3 C = inflateAlong(Mat3::diag(1e-4, 1e-4, 1e-4), d.direction, 2.0, 100.0);
  CHECK_NEAR(C(0, 0), 1e-2, 1e-6);
  CHECK_NEAR(C(1, 1), 1e-4, 1e-9);
}
