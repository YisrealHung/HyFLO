// Minimal self-contained test harness (no external dependency).
#pragma once

#include <cmath>
#include <cstdio>
#include <vector>

namespace hyflo_test {

struct TestCase {
  const char* name;
  void (*fn)();
};

inline std::vector<TestCase>& registry() {
  static std::vector<TestCase> r;
  return r;
}

inline int& failures() {
  static int f = 0;
  return f;
}

struct Registrar {
  Registrar(const char* name, void (*fn)()) { registry().push_back({name, fn}); }
};

}  // namespace hyflo_test

#define HYFLO_TEST(name)                                                    \
  static void name();                                                       \
  static hyflo_test::Registrar registrar_##name(#name, &name);              \
  static void name()

#define CHECK(cond)                                                         \
  do {                                                                      \
    if (!(cond)) {                                                          \
      std::printf("  FAILED %s:%d: %s\n", __FILE__, __LINE__, #cond);      \
      ++hyflo_test::failures();                                             \
    }                                                                       \
  } while (0)

#define CHECK_NEAR(a, b, tol)                                               \
  do {                                                                      \
    const double va_ = (a), vb_ = (b);                                      \
    if (!(std::fabs(va_ - vb_) <= (tol))) {                                 \
      std::printf("  FAILED %s:%d: %s = %.6g, expected %.6g +- %.3g\n",    \
                  __FILE__, __LINE__, #a, va_, vb_, static_cast<double>(tol)); \
      ++hyflo_test::failures();                                             \
    }                                                                       \
  } while (0)
