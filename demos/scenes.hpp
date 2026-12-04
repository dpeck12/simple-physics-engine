// Demo scenes: ready-made worlds used by the recorder (and the tests) to show the engine working.
#pragma once

#include <string>
#include <vector>

#include "spe/world.hpp"

namespace demo {

struct Camera {
    spe::Vec3 target;
    spe::Real distance = 15;
    spe::Real yaw = 0.6;    // radians around the vertical axis
    spe::Real pitch = 0.4;  // radians above the horizon
};

struct Scene {
    std::string name;         // file-safe id
    std::string title;
    std::string description;
    spe::World world;
    spe::Real seconds = 6;
    Camera camera;
};

// Builds every scene fresh, each at time zero.
std::vector<Scene> allScenes();

}  // namespace demo
