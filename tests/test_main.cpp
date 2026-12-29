#include <cstdio>
#include <cstring>

#include "test_framework.hpp"

int main(int argc, char** argv) {
  const char* filter = argc > 1 ? argv[1] : nullptr;
  int run = 0;
  for (const hyflo_test::TestCase& t : hyflo_test::registry()) {
    if (filter && !std::strstr(t.name, filter)) continue;
    const int before = hyflo_test::failures();
    std::printf("[ RUN  ] %s\n", t.name);
    t.fn();
    std::printf("[ %s ] %s\n", hyflo_test::failures() == before ? " OK " : "FAIL", t.name);
    ++run;
  }
  std::printf("\n%d tests, %d failed checks\n", run, hyflo_test::failures());
  return hyflo_test::failures() == 0 ? 0 : 1;
}
