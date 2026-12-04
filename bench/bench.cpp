// Benchmark: how many physics steps per second at different body counts.
//
//   spe_bench            prints a markdown table
//
// Workload: N boxes and spheres (alternating) dropped in a grid into a walled pit. Two phases are timed:
//   falling  - the first 2 seconds (1 s skipped, then 2 s timed): lots of new contacts every step
//   settled  - after 6 seconds: a pile at rest, which is what most scenes spend their time doing
// Each is timed three times from the same start and the best time is kept, to cut out noise from other
// programs. Only the library is timed (no recording, no printing). Build in Release mode.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>

#include "spe/collision.hpp"
#include "spe/world.hpp"

using namespace spe;

namespace {

constexpr Real kDt = 1.0 / 120;

World buildPile(int n) {
    World w;
    w.addBody(makePlane({0, 0, 0}, {0, 1, 0}));
    int side = static_cast<int>(std::ceil(std::cbrt(static_cast<double>(n))));
    Real spacing = 1.2, half = side * spacing / 2 + 0.6;
    w.addBody(makeStaticBox({1, 200, 2 * half + 2}, {-half - 0.5, 100, 0}));
    w.addBody(makeStaticBox({1, 200, 2 * half + 2}, {half + 0.5, 100, 0}));
    w.addBody(makeStaticBox({2 * half + 2, 200, 1}, {0, 100, -half - 0.5}));
    w.addBody(makeStaticBox({2 * half + 2, 200, 1}, {0, 100, half + 0.5}));
    int placed = 0;
    for (int k = 0; placed < n; ++k)
        for (int i = 0; i < side && placed < n; ++i)
            for (int j = 0; j < side && placed < n; ++j) {
                Vec3 p{(i - (side - 1) / 2.0) * spacing + 0.05 * (k % 3), 1.0 + k * spacing, (j - (side - 1) / 2.0) * spacing};
                w.addBody(placed % 2 == 0 ? makeBox(1, {0.9, 0.9, 0.9}, p) : makeSphere(1, 0.45, p));
                ++placed;
            }
    return w;
}

struct Timing {
    double microsecondsPerStep = 0;
    double avgContacts = 0;
};

// Times `steps` steps from the world's current state, best of three runs.
Timing timeSteps(const World& start, int steps) {
    double best = 1e30, contacts = 0;
    for (int rep = 0; rep < 3; ++rep) {
        World w = start;
        double sum = 0;
        auto t0 = std::chrono::steady_clock::now();
        for (int s = 0; s < steps; ++s) {
            w.step(kDt);
            sum += static_cast<double>(w.contacts().size());
        }
        auto t1 = std::chrono::steady_clock::now();
        double us = std::chrono::duration<double, std::micro>(t1 - t0).count() / steps;
        if (us < best) { best = us; contacts = sum / steps; }
    }
    return {best, contacts};
}

// Time of collision detection alone (broadphase + narrowphase) on the world's current state, best of five.
double timeDetection(const World& w) {
    double best = 1e30;
    for (int rep = 0; rep < 5; ++rep) {
        auto t0 = std::chrono::steady_clock::now();
        for (int i = 0; i < 20; ++i) {
            std::vector<Manifold> m = detectCollisions(w);
            if (m.size() == static_cast<std::size_t>(-1)) std::puts("");  // keep the call from being optimised away
        }
        auto t1 = std::chrono::steady_clock::now();
        best = std::min(best, std::chrono::duration<double, std::micro>(t1 - t0).count() / 20);
    }
    return best;
}

}  // namespace

int main() {
    std::printf("| bodies | phase | us per step | steps per second | x real time (120 Hz) | manifolds per step | of which detection (us) |\n");
    std::printf("|---:|---|---:|---:|---:|---:|---:|\n");
    for (int n : {100, 500, 1000}) {
        World w = buildPile(n);
        for (int s = 0; s < 120; ++s) w.step(kDt);  // skip the first second
        Timing falling = timeSteps(w, 240);
        double fallingDetect = timeDetection(w);
        for (int s = 0; s < 6 * 120 - 120; ++s) w.step(kDt);
        Timing settled = timeSteps(w, 240);
        double settledDetect = timeDetection(w);
        struct Row { const char* name; Timing t; double detect; };
        for (const Row& r : {Row{"falling", falling, fallingDetect}, Row{"settled", settled, settledDetect}}) {
            double sps = 1e6 / r.t.microsecondsPerStep;
            std::printf("| %d | %s | %.0f | %.0f | %.1f | %.0f | %.0f |\n", n, r.name, r.t.microsecondsPerStep, sps, sps / 120,
                        r.t.avgContacts, r.detect);
            std::fflush(stdout);
        }
    }
    return 0;
}
