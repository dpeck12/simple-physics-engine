// A tiny test harness so the project has no dependencies.
#pragma once

#include <cmath>
#include <cstdio>
#include <functional>
#include <string>
#include <vector>

namespace test {

struct Case {
    std::string name;
    std::function<void()> fn;
};
std::vector<Case>& registry();
int& failures();

struct Register {
    Register(const char* name, std::function<void()> fn) { registry().push_back({name, std::move(fn)}); }
};

}  // namespace test

#define TEST(name)                                         \
    static void name();                                    \
    static test::Register reg_##name(#name, name);         \
    static void name()

#define CHECK(cond)                                                                      \
    do {                                                                                 \
        if (!(cond)) {                                                                   \
            std::printf("    FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond);              \
            ++test::failures();                                                          \
        }                                                                                \
    } while (0)

#define CHECK_NEAR(a, b, tol)                                                                    \
    do {                                                                                         \
        double va_ = (a), vb_ = (b), t_ = (tol);                                                 \
        if (!(std::fabs(va_ - vb_) <= t_)) {                                                     \
            std::printf("    FAIL %s:%d  %s = %.12g, %s = %.12g (tol %.3g)\n", __FILE__, __LINE__, \
                        #a, va_, #b, vb_, t_);                                                   \
            ++test::failures();                                                                  \
        }                                                                                        \
    } while (0)
