// Runs every demo scene and writes what happened to viewer/data/<scene>.js, which the browser viewer plays back.
//
//   spe_record <output directory>
#include <cstdio>
#include <string>

#include "scenes.hpp"
#include "spe/collision.hpp"

using namespace spe;

namespace {

constexpr Real kDt = 1.0 / 120;
constexpr int kStepsPerFrame = 4;  // 30 frames per second

std::string jsonString(const std::string& s) {
    std::string out = "\"";
    for (char c : s) {
        if (c == '"' || c == '\\') out += '\\';
        out += c;
    }
    return out + "\"";
}

void shapeJson(std::FILE* f, const Body& b) {
    switch (b.shape.type) {
        case Shape::Type::Sphere:
            std::fprintf(f, "{\"t\":\"sphere\",\"r\":%.4f", b.shape.radius);
            break;
        case Shape::Type::Box:
            std::fprintf(f, "{\"t\":\"box\",\"h\":[%.4f,%.4f,%.4f]", b.shape.halfExtents.x, b.shape.halfExtents.y,
                         b.shape.halfExtents.z);
            break;
        case Shape::Type::Plane:
            std::fprintf(f, "{\"t\":\"plane\",\"n\":[%.4f,%.4f,%.4f]", b.shape.normal.x, b.shape.normal.y, b.shape.normal.z);
            break;
        default:
            std::fprintf(f, "{\"t\":\"none\"");
    }
    std::fprintf(f, ",\"p\":[%.4f,%.4f,%.4f],\"q\":[%.5f,%.5f,%.5f,%.5f]}", b.position.x, b.position.y, b.position.z,
                 b.orientation.w, b.orientation.x, b.orientation.y, b.orientation.z);
}

// withContacts = false leaves "c" out; the viewer then keeps showing the previous frame's contacts.
void frameJson(std::FILE* f, const World& w, const std::vector<std::size_t>& dynamic, bool withContacts) {
    std::fprintf(f, "{\"b\":[");
    for (std::size_t k = 0; k < dynamic.size(); ++k) {
        const Body& b = w.body(dynamic[k]);
        std::fprintf(f, "%s[%.3f,%.3f,%.3f,%.4f,%.4f,%.4f,%.4f]", k ? "," : "", b.position.x, b.position.y, b.position.z,
                     b.orientation.w, b.orientation.x, b.orientation.y, b.orientation.z);
    }
    std::fprintf(f, "],\"j\":[");
    for (std::size_t k = 0; k < w.jointCount(); ++k) {
        Vec3 p = w.jointAnchor(k, 0), q = w.jointAnchor(k, 1);
        std::fprintf(f, "%s[%.3f,%.3f,%.3f,%.3f,%.3f,%.3f]", k ? "," : "", p.x, p.y, p.z, q.x, q.y, q.z);
    }
    std::fprintf(f, "]");
    if (withContacts) {
        std::fprintf(f, ",\"c\":[");
        bool first = true;
        for (const Manifold& m : w.contacts()) {
            for (int i = 0; i < m.count; ++i) {
                const Contact& c = m.contacts[i];
                std::fprintf(f, "%s[%.2f,%.2f,%.2f,%.1f,%.1f,%.1f]", first ? "" : ",", c.point.x, c.point.y, c.point.z,
                             c.normal.x, c.normal.y, c.normal.z);
                first = false;
            }
        }
        std::fprintf(f, "]");
    }
    std::fprintf(f, "}");
}

bool record(demo::Scene scene, const std::string& dir) {
    std::string path = dir + "/" + scene.name + ".js";
    std::FILE* f = std::fopen(path.c_str(), "wb");
    if (!f) {
        std::fprintf(stderr, "cannot write %s\n", path.c_str());
        return false;
    }
    World& w = scene.world;

    std::vector<std::size_t> dynamic, fixed;
    for (std::size_t i = 0; i < w.bodyCount(); ++i) (w.body(i).isStatic() ? fixed : dynamic).push_back(i);

    std::fprintf(f, "window.SPE_SCENES = window.SPE_SCENES || {};\nwindow.SPE_SCENES[%s] = {\n", jsonString(scene.name).c_str());
    std::fprintf(f, "\"title\":%s,\n\"description\":%s,\n", jsonString(scene.title).c_str(), jsonString(scene.description).c_str());
    std::fprintf(f, "\"fps\":%d,\n\"camera\":{\"target\":[%.3f,%.3f,%.3f],\"distance\":%.2f,\"yaw\":%.3f,\"pitch\":%.3f},\n",
                 120 / kStepsPerFrame, scene.camera.target.x, scene.camera.target.y, scene.camera.target.z,
                 scene.camera.distance, scene.camera.yaw, scene.camera.pitch);

    std::fprintf(f, "\"statics\":[");
    for (std::size_t k = 0; k < fixed.size(); ++k) {
        std::fprintf(f, "%s", k ? "," : "");
        shapeJson(f, w.body(fixed[k]));
    }
    std::fprintf(f, "],\n\"bodies\":[");
    for (std::size_t k = 0; k < dynamic.size(); ++k) {
        std::fprintf(f, "%s", k ? "," : "");
        shapeJson(f, w.body(dynamic[k]));
    }
    std::fprintf(f, "],\n\"joints\":[");
    for (std::size_t k = 0; k < w.jointCount(); ++k) {
        const Joint& j = w.joint(k);
        const char* kind = j.type == Joint::Type::BallSocket ? "pin" : (j.frequency > 0 ? "spring" : "rod");
        std::fprintf(f, "%s\"%s\"", k ? "," : "", kind);
    }
    std::fprintf(f, "],\n\"frames\":[\n");

    int steps = static_cast<int>(scene.seconds / kDt + 0.5);
    frameJson(f, w, dynamic, true);
    int frame = 0;
    for (int s = 1; s <= steps; ++s) {
        w.step(kDt);
        if (s % kStepsPerFrame == 0) {
            ++frame;
            std::fprintf(f, ",\n");
            frameJson(f, w, dynamic, frame % 2 == 0);
        }
    }
    std::fprintf(f, "\n]};\n");
    std::fclose(f);
    std::printf("wrote %s (%zu bodies, %d steps)\n", path.c_str(), dynamic.size(), steps);
    return true;
}

}  // namespace

int main(int argc, char** argv) {
    if (argc < 2) {
        std::fprintf(stderr, "usage: spe_record <output directory>\n");
        return 2;
    }
    std::string dir = argv[1];
    std::string index = "window.SPE_SCENE_LIST = [";
    bool ok = true;
    bool first = true;
    for (demo::Scene& s : demo::allScenes()) {
        index += std::string(first ? "" : ",") + jsonString(s.name);
        first = false;
        ok = record(std::move(s), dir) && ok;
    }
    index += "];\n";
    std::FILE* f = std::fopen((dir + "/index.js").c_str(), "wb");
    if (!f) return 1;
    std::fputs(index.c_str(), f);
    std::fclose(f);
    return ok ? 0 : 1;
}
