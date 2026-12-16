// test_framework.hpp
//
// A deliberately tiny test framework, so the project builds anywhere with no
// downloads (including on the robot itself).
//
//   TEST(ring_starts_empty) {
//       tb::core::SpscRing<int, 4> ring;
//       CHECK(!ring.try_pop().has_value());
//       CHECK_EQ(ring.size(), 0u);
//   }
//
// Every TEST registers itself; tests/run_tests.cpp runs them all and exits
// non-zero if any CHECK failed.

#pragma once

#include <cmath>
#include <cstdio>
#include <functional>
#include <vector>

namespace tb::test {

struct TestCase {
    const char* name;
    std::function<void()> body;
};

inline std::vector<TestCase>& registry() {
    static std::vector<TestCase> tests;
    return tests;
}

inline int& failures() {
    static int count = 0;
    return count;
}

struct Registrar {
    Registrar(const char* name, std::function<void()> body) {
        registry().push_back({name, std::move(body)});
    }
};

inline void report_failure(const char* file, int line, const char* expr) {
    std::printf("    FAILED %s:%d  %s\n", file, line, expr);
    ++failures();
}

}  // namespace tb::test

#define TEST(name)                                                   \
    static void test_##name();                                       \
    static ::tb::test::Registrar registrar_##name(#name, test_##name); \
    static void test_##name()

#define CHECK(expr)                                                   \
    do {                                                              \
        if (!(expr)) ::tb::test::report_failure(__FILE__, __LINE__, #expr); \
    } while (0)

#define CHECK_EQ(a, b) CHECK((a) == (b))
#define CHECK_NEAR(a, b, tol) CHECK(std::abs((a) - (b)) <= (tol))
