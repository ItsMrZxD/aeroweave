// Voxel occupancy collision (model 3): docs/p2-spec.md, section P2b.
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <functional>
#include <string>
#include <vector>

#include "geometry.h"
#include "test.h"
#include "voxels.h"

namespace aw_test {
namespace {

std::string num(double v) {
    char text[40];
    std::snprintf(text, sizeof(text), "%.17g", v);
    return text;
}

std::string drone(int id, double x, double y, double z) {
    return "{\"id\":" + std::to_string(id) + ",\"type\":\"quad\",\"x\":" + num(x) +
           ",\"y\":" + num(y) + ",\"z\":" + num(z) + "}";
}

// A 100 x 100 x 40 world on model 3 with one drone type, "quad": exact sensors
// and a ring of range beams (rows level and 0.3 rad up and down, down, up).
std::string scene(const std::string& drones, const std::string& extra = "",
                  const std::string& more = "") {
    return "{\"format\":1,\"model\":3,\"name\":\"voxels\","
           "\"world\":{\"width\":100,\"height\":100,\"ceiling\":40},\"time_limit\":100000," +
           extra +
           "\"drone_types\":{\"quad\":{\"radius\":0.5,\"max_speed\":8,\"max_accel\":5,"
           "\"response_time\":0.2,\"drag\":0," + more +
           "\"baro_noise\":0,\"baro_drift\":0,\"range_rows\":[0,0.3,-0.3],"
           "\"range_down\":true,\"range_up\":true,\"sensors\":{\"position_noise\":0,"
           "\"velocity_noise\":0,\"heading_noise\":0,"
           "\"range\":{\"beams\":16,\"fov\":6.283185307179586,\"max_range\":38,\"noise\":0}}}},"
           "\"drones\":[" + drones + "]}";
}

aw_command3 velocity(double vx, double vy, double vz = 0.0) {
    return {0, AW_CMD_VELOCITY3, vx, vy, vz, 0.0};
}

void run(aw::World& w, int steps, const std::vector<aw_command3>& cmds = {}) {
    for (int k = 0; k < steps && !w.done(); ++k) {
        std::string error;
        CHECK(w.step3(cmds.data(), static_cast<int>(cmds.size()), error) == AW_OK);
    }
}

std::vector<aw_state3> truth3(const aw::World& w) {
    std::vector<aw_state3> out(w.drone_count());
    w.truth3(out.data());
    return out;
}

std::vector<aw_range3> ranges3(const aw::World& w) {
    std::vector<aw_range3> out(w.ranges().size());
    w.ranges3(out.data());
    return out;
}

const aw_range3* beam_of(const std::vector<aw_range3>& r, int drone_id, int beam) {
    for (const aw_range3& b : r) {
        if (b.drone_id == drone_id && b.beam == beam) return &b;
    }
    return nullptr;
}

// A grid and its packed bits, with the layout of voxels.h.
struct Built {
    double ox, oy, oz, cell;
    int nx, ny, nz;
    std::vector<uint8_t> bits;
};

Built build(double ox, double oy, double oz, double cell, int nx, int ny, int nz,
            const std::function<bool(int, int, int)>& solid) {
    Built b{ox, oy, oz, cell, nx, ny, nz,
            std::vector<uint8_t>((static_cast<size_t>(nx) * ny * nz + 7) / 8, 0)};
    for (int ix = 0; ix < nx; ++ix) {
        for (int iy = 0; iy < ny; ++iy) {
            for (int iz = 0; iz < nz; ++iz) {
                if (!solid(ix, iy, iz)) continue;
                const size_t n = (static_cast<size_t>(ix) * ny + iy) * nz + iz;
                b.bits[n >> 3] = static_cast<uint8_t>(b.bits[n >> 3] | (1u << (n & 7)));
            }
        }
    }
    return b;
}

int attach(aw::World& w, const Built& b, std::string& error) {
    return w.set_voxels(b.ox, b.oy, b.oz, b.cell, b.nx, b.ny, b.nz, b.bits.data(),
                        static_cast<int>(b.bits.size()), error);
}

void attach_ok(aw::World& w, const Built& b) {
    std::string error;
    CHECK(attach(w, b, error) == AW_OK);
    if (!error.empty()) std::printf("  %s\n", error.c_str());
}

// The tower: x 40..46, y 40..46, z 0..10, every cell solid.
Built tower() {
    return build(40, 40, 0, 1.0, 6, 6, 10, [](int, int, int) { return true; });
}

const char* const kTowerPrism =
    R"("obstacles":[{"type":"rect","x":40,"y":40,"w":6,"h":6,"z1":10}],)";

/* ---- The proof: a drone stops at the wall, a beam reads the distance ------- */

void test_tower_wall() {
    aw::World w = make_world(scene(drone(0, 30, 43, 5)));
    attach_ok(w, tower());

    // Beam 0 is level and straight ahead (heading 0, first of 16 beams is at -pi + a
    // half step, so look at the beam nearest to ahead): 10 m to the wall at x = 40.
    const std::vector<aw_range3> r = ranges3(w);
    double ahead = 1e9;  // the level row, the beam with the smallest |angle|
    double reading = -1.0;
    for (int beam = 0; beam < 16; ++beam) {
        const aw_range3* b = beam_of(r, 0, beam);
        if (std::fabs(b->angle) < ahead) {
            ahead = std::fabs(b->angle);
            reading = b->distance;
        }
    }
    CHECK(ahead < 0.2);
    CHECK(reading > 10.0 && reading < 10.0 / std::cos(ahead) + 1e-9);
    // The beam straight down hits the ground; up, the ceiling.
    CHECK(near(beam_of(r, 0, 48)->distance, 5.0) && near(beam_of(r, 0, 49)->distance, 35.0));

    // Flown into the wall: one collision with an obstacle, lost as crashed, at x = 39.5 or
    // just short of it.
    run(w, 400, {velocity(8, 0, 0)});
    const std::vector<aw_event> events = drain(w);
    CHECK(count_type(events, AW_EV_COLLISION) == 1);
    for (const aw_event& e : events) {
        if (e.type == AW_EV_COLLISION) CHECK(e.value == 1.0 && e.drone_id == 0);
    }
    const aw_state3 s = truth3(w)[0];
    CHECK(s.status == AW_DRONE_CRASHED);
    CHECK(s.x >= 39.5 - 1e-9 && s.x < 40.0);  // it never got inside
}

void test_tower_beam_exact() {
    // One beam straight ahead, no spread: exactly 10 m.
    std::string one = scene(drone(0, 30, 43, 5));
    one = with(one, "\"beams\":16,\"fov\":6.283185307179586", "\"beams\":1,\"fov\":0.001");
    one = with(one, "\"range_rows\":[0,0.3,-0.3]", "\"range_rows\":[0]");
    aw::World w = make_world(one);
    attach_ok(w, tower());
    const std::vector<aw_range3> r = ranges3(w);
    CHECK(r.size() == 3);
    CHECK(near(beam_of(r, 0, 0)->distance, 10.0));
    CHECK(near(beam_of(r, 0, 1)->distance, 5.0));  // down: the ground

    // From above the tower, down: its top.
    std::string above = with(one, "\"y\":43,\"z\":5", "\"y\":43,\"z\":15");
    above = with(above, "\"x\":30", "\"x\":43");
    aw::World top = make_world(above);
    attach_ok(top, tower());
    CHECK(near(beam_of(ranges3(top), 0, 1)->distance, 5.0));
    // And from under the open end of a floating slab, up.
    const Built slab = build(40, 40, 20, 1.0, 6, 6, 2, [](int, int, int) { return true; });
    std::string under = with(one, "\"x\":30", "\"x\":43");
    aw::World up = make_world(under);
    attach_ok(up, slab);
    CHECK(near(beam_of(ranges3(up), 0, 2)->distance, 15.0));
}

/* ---- Prisms and voxels give the same flight and the same readings ---------- */

void test_same_as_prism() {
    const std::string drones = drone(0, 30, 43, 5) + "," + drone(1, 43, 30, 5) + "," +
                               drone(2, 43, 50, 12) + "," + drone(3, 35, 35, 5) + "," +
                               drone(4, 43, 43, 15) + "," + drone(5, 38, 43, 3) + "," +
                               drone(6, 50, 43, 8) + "," + drone(7, 43, 43, 10.5);
    aw::World prism = make_world(scene(drones, kTowerPrism));
    aw::World voxel = make_world(scene(drones));
    attach_ok(voxel, tower());
    const std::vector<aw_range3> a = ranges3(prism);
    const std::vector<aw_range3> b = ranges3(voxel);
    CHECK(a.size() == b.size() && a.size() == 8 * 50);
    int different = 0;
    for (size_t k = 0; k < std::min(a.size(), b.size()); ++k) {
        if (!near(a[k].distance, b[k].distance, 1e-9)) {
            ++different;
            std::printf("  drone %d beam %d: prism %.12g voxel %.12g\n", a[k].drone_id, a[k].beam,
                        a[k].distance, b[k].distance);
        }
    }
    CHECK(different == 0);

    // The same flights: into each side and down onto the top.
    for (int dir = 0; dir < 4; ++dir) {
        const double sx[] = {30, 56, 43, 43};
        const double sy[] = {43, 43, 30, 56};
        const double vx[] = {8, -8, 0, 0};
        const double vy[] = {0, 0, 8, -8};
        const std::string one = drone(0, sx[dir], sy[dir], 5);
        aw::World p = make_world(scene(one, kTowerPrism));
        aw::World v = make_world(scene(one));
        attach_ok(v, tower());
        run(p, 400, {velocity(vx[dir], vy[dir])});
        run(v, 400, {velocity(vx[dir], vy[dir])});
        const aw_state3 sp = truth3(p)[0];
        const aw_state3 sv = truth3(v)[0];
        CHECK(sp.status == AW_DRONE_CRASHED && sv.status == AW_DRONE_CRASHED);
        CHECK(sp.x == sv.x && sp.y == sv.y && sp.z == sv.z);
        CHECK(drain(p).size() == drain(v).size());
    }
}

void test_top_rest_and_crash() {
    const std::string start = drone(0, 43, 43, 15);
    // A soft arrival rests on the top, like on a prism; a sideways command does
    // not slide it off.
    for (const bool voxels : {false, true}) {
        aw::World w = make_world(voxels ? scene(start) : scene(start, kTowerPrism));
        if (voxels) attach_ok(w, tower());
        run(w, 400, {velocity(0, 0, -1)});
        CHECK(truth3(w)[0].z == 10.5 && truth3(w)[0].vz == 0.0);
        CHECK(truth3(w)[0].status == AW_DRONE_ACTIVE && drain(w).empty());
        run(w, 50, {velocity(5, 0, -1)});
        CHECK(truth3(w)[0].x == 43.0 && truth3(w)[0].z == 10.5);
        run(w, 100, {velocity(0, 0, 2)});  // and it can fly up again
        CHECK(truth3(w)[0].z > 12.0 && drain(w).empty());
    }
    // A fast arrival is a crash, scored as an obstacle hit.
    aw::World hard = make_world(scene(start, "", "\"max_descent\":6,"));
    attach_ok(hard, tower());
    run(hard, 300, {velocity(0, 0, -5)});
    const aw_state3 s = truth3(hard)[0];
    int hits = 0;
    for (const aw_event& e : drain(hard)) {
        if (e.type == AW_EV_COLLISION) {
            ++hits;
            CHECK(e.value == 1.0);
        }
    }
    CHECK(hits == 1 && s.status == AW_DRONE_CRASHED && s.z == 10.5);

    // With collisions off there are no voxel tops either, only the ground; the
    // beams still see the tower.
    aw::World ghost = make_world(scene(start, "\"collisions\":\"ignore\","));
    attach_ok(ghost, tower());
    CHECK(near(beam_of(ranges3(ghost), 0, 48)->distance, 5.0));
    run(ghost, 1000, {velocity(0, 0, -1)});
    CHECK(truth3(ghost)[0].z == 0.0 && truth3(ghost)[0].status == AW_DRONE_ACTIVE);
}

void test_gap_in_wall() {
    // A wall at x 40..41 with a gap at y 49..51 (cells 49 and 50) up to the ceiling.
    const Built wall = build(40, 0, 0, 1.0, 1, 100, 40, [](int, int iy, int) {
        return iy != 49 && iy != 50;
    });
    aw::World through = make_world(scene(drone(0, 30, 50, 5)));
    attach_ok(through, wall);
    run(through, 300, {velocity(5, 0, 0)});
    CHECK(truth3(through)[0].x > 45.0 && truth3(through)[0].status == AW_DRONE_ACTIVE);
    CHECK(drain(through).empty());

    aw::World into = make_world(scene(drone(0, 30, 47, 5)));
    attach_ok(into, wall);
    run(into, 300, {velocity(5, 0, 0)});
    CHECK(truth3(into)[0].status == AW_DRONE_CRASHED && truth3(into)[0].x < 40.0);

    // A beam through the gap goes on to the world's far side.
    std::string one = scene(drone(0, 30, 50, 5));
    one = with(one, "\"beams\":16,\"fov\":6.283185307179586", "\"beams\":1,\"fov\":0.001");
    one = with(one, "\"range_rows\":[0,0.3,-0.3]", "\"range_rows\":[0]");
    aw::World beam = make_world(one);
    attach_ok(beam, wall);
    CHECK(near(beam_of(ranges3(beam), 0, 0)->distance, 38.0));  // max range
}

void test_prisms_and_voxels_together() {
    std::string one = scene(
        drone(0, 30, 43, 5),
        R"("obstacles":[{"type":"rect","x":33,"y":40,"w":2,"h":6,"z1":10},)"
        R"({"type":"rect","x":50,"y":40,"w":2,"h":6,"z1":10}],)");
    one = with(one, "\"beams\":16,\"fov\":6.283185307179586", "\"beams\":1,\"fov\":0.001");
    one = with(one, "\"range_rows\":[0,0.3,-0.3]", "\"range_rows\":[0]");
    aw::World w = make_world(one);
    attach_ok(w, tower());
    CHECK(near(beam_of(ranges3(w), 0, 0)->distance, 3.0));  // the prism is nearer
    aw::World behind = make_world(with(one, "\"x\":33", "\"x\":47"));
    attach_ok(behind, tower());
    CHECK(near(beam_of(ranges3(behind), 0, 0)->distance, 10.0));  // the voxels are nearer

    // Either one stops a drone.
    aw::World p = make_world(scene(drone(0, 30, 43, 5),
                                   R"("obstacles":[{"type":"rect","x":33,"y":40,"w":2,"h":6,"z1":10}],)"));
    attach_ok(p, tower());
    run(p, 300, {velocity(8, 0, 0)});
    CHECK(truth3(p)[0].x < 33.0 && truth3(p)[0].status == AW_DRONE_CRASHED);
}

void test_set_voxels_errors() {
    std::string error;
    const Built b = tower();

    aw::World m2 = make_world(
        R"({"format":1,"model":2,"name":"flat","world":{"width":100,"height":100},)"
        R"("time_limit":10,"drone_types":{"quad":{"radius":0.5,"max_speed":8,"max_accel":5,)"
        R"("response_time":0.2}},"drones":[{"id":0,"type":"quad","x":10,"y":10}]})");
    CHECK(false == (attach(m2, b, error) == AW_OK));
    CHECK(error.find("model 3") != std::string::npos);

    aw::World w = make_world(scene(drone(0, 30, 43, 5)));
    Built bad = b;
    bad.bits.pop_back();
    CHECK(attach(w, bad, error) == AW_ERR_INVALID_ARG);
    bad = b;
    bad.cell = 0.0;
    CHECK(attach(w, bad, error) == AW_ERR_INVALID_ARG);
    bad = b;
    bad.nz = 0;
    CHECK(attach(w, bad, error) == AW_ERR_INVALID_ARG);
    CHECK(w.set_voxels(0, 0, 0, 1, 2, 2, 2, nullptr, 1, error) == AW_ERR_INVALID_ARG);

    // A drone may not start inside a solid cell (resting on a top is fine).
    aw::World inside = make_world(scene(drone(0, 43, 43, 5)));
    CHECK(attach(inside, b, error) == AW_ERR_INVALID_ARG);
    CHECK(error.find("starts inside") != std::string::npos);
    CHECK(near(beam_of(ranges3(inside), 0, 48)->distance, 5.0));  // nothing was attached
    aw::World on_top = make_world(scene(drone(0, 43, 43, 10.5)));
    CHECK(attach(on_top, b, error) == AW_OK);

    // Only before the first step; again before it replaces the grid.
    CHECK(attach(w, b, error) == AW_OK);
    CHECK(attach(w, b, error) == AW_OK);
    run(w, 1);
    CHECK(attach(w, b, error) == AW_ERR_INVALID_ARG);
    CHECK(error.find("first step") != std::string::npos);
}

void test_no_voxels_no_change() {
    // A world without a grid, and one with an empty grid, fly alike.
    const std::string flight = drone(0, 30, 43, 5);
    aw::World a = make_world(scene(flight, kTowerPrism));
    aw::World b = make_world(scene(flight, kTowerPrism));
    attach_ok(b, build(0, 0, 0, 1.0, 2, 2, 2, [](int, int, int) { return false; }));
    run(a, 200, {velocity(6, 0, 0)});
    run(b, 200, {velocity(6, 0, 0)});
    const aw_state3 sa = truth3(a)[0];
    const aw_state3 sb = truth3(b)[0];
    CHECK(sa.x == sb.x && sa.z == sb.z && sa.status == sb.status);
    CHECK(a.snapshot().size() == b.snapshot().size());
}

/* ---- The grid walk and the touch test against brute force ------------------ */

struct Lcg {
    uint64_t s = 88172645463325252ULL;
    double next() {  // 0..1
        s = s * 6364136223846793005ULL + 1442695040888963407ULL;
        return static_cast<double>(s >> 11) / 9007199254740992.0;
    }
};

void test_walk_against_brute_force() {
    Lcg rng;
    const int n = 8;
    aw::VoxelGrid g;
    g.ox = -2.0;
    g.oy = 1.0;
    g.oz = 0.5;
    g.cell = 0.75;
    g.nx = g.ny = g.nz = n;
    g.bits.assign((n * n * n + 7) / 8, 0);
    std::vector<aw::Obstacle> cells;  // the solid cells as boxes
    for (int ix = 0; ix < n; ++ix) {
        for (int iy = 0; iy < n; ++iy) {
            for (int iz = 0; iz < n; ++iz) {
                if (rng.next() > 0.3) continue;
                const size_t k = (static_cast<size_t>(ix) * n + iy) * n + iz;
                g.bits[k >> 3] = static_cast<uint8_t>(g.bits[k >> 3] | (1u << (k & 7)));
                aw::Obstacle o;
                o.min_x = g.ox + ix * g.cell;
                o.max_x = o.min_x + g.cell;
                o.min_y = g.oy + iy * g.cell;
                o.max_y = o.min_y + g.cell;
                o.z0 = g.oz + iz * g.cell;
                o.z1 = o.z0 + g.cell;
                cells.push_back(o);
            }
        }
    }
    CHECK(cells.size() > 50);

    const double size = n * g.cell;
    int bad = 0;
    int hits = 0;
    for (int k = 0; k < 4000; ++k) {
        // From anywhere in and around the box, any direction.
        const aw::Vec3 p{g.ox + (rng.next() * 2.0 - 0.5) * size, g.oy + (rng.next() * 2.0 - 0.5) * size,
                         g.oz + (rng.next() * 2.0 - 0.5) * size};
        aw::Vec3 d{rng.next() * 2.0 - 1.0, rng.next() * 2.0 - 1.0, rng.next() * 2.0 - 1.0};
        const double len = std::sqrt(d.x * d.x + d.y * d.y + d.z * d.z);
        if (len < 1e-3) continue;
        d = {d.x / len, d.y / len, d.z / len};
        const double limit = 3.0 + rng.next() * 12.0;
        double brute = limit;
        for (const aw::Obstacle& o : cells) brute = aw::ray_prism(o, p, d, brute);
        const double walk = aw::ray_voxels(g, p, d, limit);
        if (brute < limit) ++hits;
        if (std::fabs(brute - walk) > 1e-9) ++bad;
    }
    CHECK(hits > 500);
    CHECK(bad == 0);

    // Axis-aligned rays (zero components) as well.
    for (int k = 0; k < 600; ++k) {
        const aw::Vec3 p{g.ox + (rng.next() * 1.4 - 0.2) * size, g.oy + (rng.next() * 1.4 - 0.2) * size,
                         g.oz + (rng.next() * 1.4 - 0.2) * size};
        const int axis = k % 3;
        const double sign = (k / 3) % 2 ? 1.0 : -1.0;
        const aw::Vec3 d{axis == 0 ? sign : 0.0, axis == 1 ? sign : 0.0, axis == 2 ? sign : 0.0};
        double brute = 20.0;
        for (const aw::Obstacle& o : cells) brute = aw::ray_prism(o, p, d, brute);
        if (std::fabs(brute - aw::ray_voxels(g, p, d, 20.0)) > 1e-9) ++bad;
    }
    CHECK(bad == 0);

    // The cylinder test.
    int wrong = 0;
    int touching = 0;
    for (int k = 0; k < 4000; ++k) {
        const aw::Vec3 c{g.ox + (rng.next() * 1.6 - 0.3) * size, g.oy + (rng.next() * 1.6 - 0.3) * size,
                         g.oz + (rng.next() * 1.6 - 0.3) * size};
        const double r = 0.1 + rng.next() * 0.9;
        bool brute = false;
        for (const aw::Obstacle& o : cells) {
            if (aw::disk_touches(o, {c.x, c.y}, r) && aw::heights_overlap(o, c.z, r)) brute = true;
        }
        const bool walk = aw::voxels_touch(g, c, r, aw::kRestSlack);
        touching += brute;
        wrong += brute != walk;
    }
    CHECK(touching > 300);
    CHECK(wrong == 0);
}

}  // namespace

std::vector<Test> voxel_tests() {
    return {{"voxel_tower_wall", test_tower_wall},
            {"voxel_tower_beam", test_tower_beam_exact},
            {"voxel_same_as_prism", test_same_as_prism},
            {"voxel_top_rest_and_crash", test_top_rest_and_crash},
            {"voxel_gap_in_wall", test_gap_in_wall},
            {"voxel_with_prisms", test_prisms_and_voxels_together},
            {"voxel_set_errors", test_set_voxels_errors},
            {"voxel_none_no_change", test_no_voxels_no_change},
            {"voxel_walk_brute_force", test_walk_against_brute_force}};
}

}  // namespace aw_test
