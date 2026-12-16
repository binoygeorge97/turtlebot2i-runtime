// run_tests.cpp — runs every TEST(...) linked into this binary.

#include <cstdio>

#include "test_framework.hpp"

int main() {
    int failed_tests = 0;
    for (const auto& test : tb::test::registry()) {
        const int before = tb::test::failures();
        test.body();
        const bool ok = tb::test::failures() == before;
        std::printf("%s  %s\n", ok ? "pass" : "FAIL", test.name);
        if (!ok) ++failed_tests;
    }
    std::printf("\n%zu tests, %d failed\n", tb::test::registry().size(), failed_tests);
    return failed_tests == 0 ? 0 : 1;
}
