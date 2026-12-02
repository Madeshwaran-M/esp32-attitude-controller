// SPDX-License-Identifier: MIT
// Small test harness so the host build needs nothing but a compiler.
//
//   TEST_CASE("name") { CHECK(a == b); CHECK_NEAR(x, y, tol); REQUIRE(ok); }
//
// Cases register themselves at static init. core_tests [filter] runs the ones
// whose name contains filter.
#pragma once

#include <cmath>
#include <cstdio>
#include <functional>
#include <string>
#include <vector>

namespace th {

struct TestCase {
  const char* name;
  const char* file;
  std::function<void()> fn;
};

struct Stats {
  int checks = 0;
  int failures = 0;
};

inline std::vector<TestCase>& registry() {
  static std::vector<TestCase> r;
  return r;
}
inline Stats& stats() {
  static Stats s;
  return s;
}

struct Registrar {
  Registrar(const char* name, const char* file, std::function<void()> fn) {
    registry().push_back({name, file, std::move(fn)});
  }
};

struct RequireFailed {};

inline bool report(bool ok, const char* expr, const char* file, int line,
                   const std::string& detail = {}) {
  ++stats().checks;
  if (!ok) {
    ++stats().failures;
    std::printf("    FAIL %s:%d: %s %s\n", file, line, expr, detail.c_str());
  }
  return ok;
}

inline std::string near_detail(double a, double b, double tol) {
  char buf[128];
  std::snprintf(buf, sizeof buf, "(%.6g vs %.6g, |diff| %.3g > tol %.3g)", a, b,
                std::fabs(a - b), tol);
  return buf;
}

}  // namespace th

#define TH_CAT2(a, b) a##b
#define TH_CAT(a, b) TH_CAT2(a, b)
#define TH_UNIQUE(base) TH_CAT(base, __LINE__)

#define TEST_CASE(name)                                                                    \
  static void TH_UNIQUE(th_test_fn_)();                                                    \
  static const ::th::Registrar TH_UNIQUE(th_reg_)(name, __FILE__, &TH_UNIQUE(th_test_fn_)); \
  static void TH_UNIQUE(th_test_fn_)()

#define CHECK(expr) ::th::report(static_cast<bool>(expr), #expr, __FILE__, __LINE__)

#define CHECK_NEAR(a, b, tol)                                                          \
  do {                                                                                 \
    const double th_a_ = static_cast<double>(a), th_b_ = static_cast<double>(b);       \
    const double th_t_ = static_cast<double>(tol);                                     \
    ::th::report(std::fabs(th_a_ - th_b_) <= th_t_, #a " ~= " #b, __FILE__, __LINE__, \
                 ::th::near_detail(th_a_, th_b_, th_t_));                              \
  } while (0)

#define REQUIRE(expr)                                                                \
  do {                                                                               \
    if (!::th::report(static_cast<bool>(expr), #expr, __FILE__, __LINE__))           \
      throw ::th::RequireFailed{};                                                   \
  } while (0)
