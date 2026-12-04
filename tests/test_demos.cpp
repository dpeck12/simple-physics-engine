#include <algorithm>
#include <cmath>

#include "../demos/scenes.hpp"
#include "test.hpp"

using namespace spe;

TEST(every_demo_scene_runs_and_stays_finite_and_in_bounds) {
    for (demo::Scene& s : demo::allScenes()) {
        int steps = static_cast<int>(s.seconds * 120);
        for (int i = 0; i < steps; ++i) s.world.step(1.0 / 120);
        bool ok = true;
        for (std::size_t i = 0; i < s.world.bodyCount(); ++i) {
            const Body& b = s.world.body(i);
            if (b.shape.type == Shape::Type::Plane) continue;
            ok = ok && std::isfinite(b.position.x) && std::isfinite(b.position.y) && std::isfinite(b.position.z) &&
                 length(b.position) < 200;
        }
        if (!ok) std::printf("    scene %s left the world or went non-finite\n", s.name.c_str());
        CHECK(ok);
    }
}

TEST(pyramid_scene_stands_and_the_hit_scene_knocks_it_down) {
    auto top = [](const char* name) {
        for (demo::Scene& s : demo::allScenes()) {
            if (s.name != name) continue;
            for (int i = 0; i < 6 * 120; ++i) s.world.step(1.0 / 120);
            // Highest body.
            Real best = 0;
            for (std::size_t i = 0; i < s.world.bodyCount(); ++i)
                if (s.world.body(i).shape.type != Shape::Type::Plane) best = std::max(best, s.world.body(i).position.y);
            return best;
        }
        return Real(-1);
    };
    CHECK_NEAR(top("pyramid"), 3.5, 0.1);
    CHECK(top("pyramid_hit") < 3.0);
}

TEST(demo_scenes_are_deterministic) {
    auto a = demo::allScenes(), b = demo::allScenes();
    for (std::size_t k = 0; k < a.size(); ++k) {
        for (int i = 0; i < 360; ++i) {
            a[k].world.step(1.0 / 120);
            b[k].world.step(1.0 / 120);
        }
        bool same = true;
        for (std::size_t i = 0; i < a[k].world.bodyCount(); ++i)
            same = same && a[k].world.body(i).position == b[k].world.body(i).position;
        CHECK(same);
    }
}
