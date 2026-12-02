// SPDX-License-Identifier: MIT
#include <cstdio>
#include <cstring>

#include "harness.hpp"

int main(int argc, char** argv) {
  const char* filter = argc > 1 ? argv[1] : nullptr;
  int run = 0, failed_cases = 0;
  for (const auto& tc : th::registry()) {
    if (filter != nullptr && std::strstr(tc.name, filter) == nullptr) continue;
    const int before = th::stats().failures;
    try {
      tc.fn();
    } catch (const th::RequireFailed&) {
      // already reported
    } catch (const std::exception& e) {
      ++th::stats().failures;
      std::printf("    EXCEPTION: %s\n", e.what());
    }
    ++run;
    const bool ok = th::stats().failures == before;
    if (!ok) ++failed_cases;
    std::printf("[%s] %s\n", ok ? " OK " : "FAIL", tc.name);
  }
  std::printf("\n%d test cases, %d passed, %d failed | %d checks, %d failed\n", run,
              run - failed_cases, failed_cases, th::stats().checks, th::stats().failures);
  return failed_cases == 0 && run > 0 ? 0 : 1;
}
