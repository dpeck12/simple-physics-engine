#include "test.hpp"

namespace test {
std::vector<Case>& registry() {
    static std::vector<Case> r;
    return r;
}
int& failures() {
    static int f = 0;
    return f;
}
}  // namespace test

int main() {
    int failedCases = 0;
    for (const auto& c : test::registry()) {
        int before = test::failures();
        c.fn();
        bool ok = test::failures() == before;
        std::printf("%s %s\n", ok ? "ok  " : "FAIL", c.name.c_str());
        if (!ok) ++failedCases;
    }
    std::printf("\n%zu tests, %d failed\n", test::registry().size(), failedCases);
    return failedCases == 0 ? 0 : 1;
}
