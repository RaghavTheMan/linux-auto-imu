// SPDX-License-Identifier: GPL-2.0
#pragma once

#include <cmath>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

namespace auto_imu_test {

struct TestEntry {
    const char* name;
    void (*fn)();
};

inline std::vector<TestEntry>& registry() {
    static std::vector<TestEntry> tests;
    return tests;
}

struct Registrar {
    Registrar(const char* name, void (*fn)()) {
        registry().push_back({name, fn});
    }
};

inline int& failure_count() {
    static int failures = 0;
    return failures;
}

inline void fail(const char* file, int line, const std::string& msg) {
    ++failure_count();
    std::cerr << "  FAIL [" << file << ":" << line << "] " << msg << "\n";
}

inline int run_all(const char* suite_name) {
    int failed_tests = 0;
    for (const auto& t : registry()) {
        const int before = failure_count();
        t.fn();
        if (failure_count() == before) {
            std::cout << "[PASS] " << suite_name << "::" << t.name << "\n";
        } else {
            ++failed_tests;
            std::cout << "[FAIL] " << suite_name << "::" << t.name << "\n";
        }
    }
    if (failed_tests > 0) {
        std::cerr << suite_name << ": " << failed_tests << " test(s) failed\n";
        return 1;
    }
    std::cout << suite_name << ": " << registry().size() << " test(s) passed\n";
    return 0;
}

}  // namespace auto_imu_test

#define TEST_CASE(name)                                                       \
    static void test_fn_##name();                                             \
    static ::auto_imu_test::Registrar reg_##name(#name, &test_fn_##name);     \
    static void test_fn_##name()

#define CHECK(expr)                                                           \
    do {                                                                      \
        if (!(expr)) {                                                        \
            ::auto_imu_test::fail(__FILE__, __LINE__,                         \
                                  std::string("CHECK failed: ") + #expr);     \
        }                                                                     \
    } while (0)

#define CHECK_EQ(lhs, rhs)                                                    \
    do {                                                                      \
        const auto& _l = (lhs);                                               \
        const auto& _r = (rhs);                                               \
        if (!(_l == _r)) {                                                    \
            std::ostringstream _oss;                                          \
            _oss << "CHECK_EQ failed: " << #lhs << " (" << _l                 \
                 << ") != " << #rhs << " (" << _r << ")";                     \
            ::auto_imu_test::fail(__FILE__, __LINE__, _oss.str());            \
        }                                                                     \
    } while (0)

#define CHECK_NEAR(lhs, rhs, tol)                                             \
    do {                                                                      \
        const double _l = static_cast<double>(lhs);                           \
        const double _r = static_cast<double>(rhs);                           \
        const double _t = static_cast<double>(tol);                           \
        if (!std::isfinite(_l) || !std::isfinite(_r) ||                       \
            std::fabs(_l - _r) > _t) {                                        \
            std::ostringstream _oss;                                          \
            _oss << "CHECK_NEAR failed: |" << _l << " - " << _r               \
                 << "| > " << _t;                                             \
            ::auto_imu_test::fail(__FILE__, __LINE__, _oss.str());            \
        }                                                                     \
    } while (0)
