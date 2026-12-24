// Simulation side only. Nearest intersection of the TM99 pavement triangles
// and finite view-facing surfels. Their centres are the GLB scenery vertices.
#include "pix_gnss.h"
#include <algorithm>
#include <array>
#include <memory>
#include <vector>

namespace {
struct Vec {
    float x, y, z;
    float operator[](int i) const { return i == 0 ? x : i == 1 ? y : z; }
    Vec operator-(Vec v) const { return {x - v.x, y - v.y, z - v.z}; }
    Vec operator+(Vec v) const { return {x + v.x, y + v.y, z + v.z}; }
    Vec operator*(float s) const { return {x * s, y * s, z * s}; }
    Vec cross(Vec b) const { return {y * b.z - z * b.y, z * b.x - x * b.z, x * b.y - y * b.x}; }
    float dot(Vec b) const { return x * b.x + y * b.y + z * b.z; }
};
static_assert(sizeof(Vec) == 12);
struct Item {
    Vec a, b, c;
    bool disk;
};
struct Node {
    Vec lo{1e9f, 1e9f, 1e9f}, hi{-1e9f, -1e9f, -1e9f};
    int start = 0, count = 0, right = 0;
    void extend(Vec p) {
        lo = {std::min(lo.x, p.x), std::min(lo.y, p.y), std::min(lo.z, p.z)};
        hi = {std::max(hi.x, p.x), std::max(hi.y, p.y), std::max(hi.z, p.z)};
    }
    bool hit(Vec o, Vec inv, float limit) const {
        float near = 0.f;
        for (int i = 0; i < 3; i++) {
            float a = (lo[i] - o[i]) * inv[i], b = (hi[i] - o[i]) * inv[i];
            near = std::max(near, std::min(a, b));
            limit = std::min(limit, std::max(a, b));
        }
        return near <= limit;
    }
};
struct World {
    std::vector<Item> objects;
    std::vector<Node> nodes;
    static constexpr float radius = .105f;
    int build(int start, int end) {
        int here = nodes.size();
        nodes.emplace_back();
        Node n;
        for (int k = start; k < end; k++) {
            const auto &p = objects[k];
            if (p.disk) {
                Vec pad{radius, radius, radius};
                n.extend(p.a - pad);
                n.extend(p.a + pad);
            } else {
                n.extend(p.a);
                n.extend(p.a + p.b);
                n.extend(p.a + p.c);
            }
        }
        if (end - start <= 10) {
            n.start = start;
            n.count = end - start;
        } else {
            auto size = n.hi - n.lo;
            int axis = size.x > size.y ? 0 : 1;
            if (size.z > size[axis])
                axis = 2;
            int mid = (start + end) / 2;
            std::nth_element(
                objects.begin() + start, objects.begin() + mid, objects.begin() + end,
                [axis](const Item &a, const Item &b) { return a.a[axis] < b.a[axis]; });
            build(start, mid);
            n.right = build(mid, end);
        }
        nodes[here] = n;
        return here;
    }
    float trace(Vec o, Vec d) const {
        auto recip = [](float x) {
            return std::abs(x) < 1.e-10f ? std::copysign(1.e10f, x) : 1.f / x;
        };
        Vec inv{recip(d.x), recip(d.y), recip(d.z)};
        int stack[48]{}, len = 1;
        float best = 200.f;
        while (len) {
            int id = stack[--len];
            auto &n = nodes[id];
            if (!n.hit(o, inv, best))
                continue;
            if (n.right) {
                stack[len++] = n.right;
                stack[len++] = id + 1;
                continue;
            }
            for (int k = n.start; k < n.start + n.count; k++) {
                const auto &p = objects[k];
                if (p.disk) {
                    auto v = p.a - o;
                    float t = v.dot(d);
                    if (t < .3f || t >= best)
                        continue;
                    auto h = v - d * t;
                    if (h.dot(h) < radius * radius)
                        best = t;
                } else {
                    auto h = d.cross(p.c);
                    float det = p.b.dot(h);
                    if (std::abs(det) < 1e-8f)
                        continue;
                    auto s = o - p.a;
                    float u = s.dot(h) / det;
                    if (u < 0 || u > 1)
                        continue;
                    auto q = s.cross(p.b);
                    float v = d.dot(q) / det;
                    if (v < 0 || u + v > 1)
                        continue;
                    float t = p.c.dot(q) / det;
                    if (t >= .3f && t < best)
                        best = t;
                }
            }
        }
        return best < 200.f ? best : 0.f;
    }
};
} // namespace
extern "C" void *build_scene(const Vec *mesh, int n, const Vec *points, int m) {
    auto w = std::make_unique<World>();
    w->objects.reserve(n + m);
    for (int i = 0; i < 3 * n; i += 3)
        w->objects.push_back({mesh[i], mesh[i + 1] - mesh[i], mesh[i + 2] - mesh[i], false});
    for (int i = 0; i < m; i++)
        w->objects.push_back({points[i], {}, {}, true});
    w->build(0, n + m);
    return w.release();
}
extern "C" void free_scene(World *w) { delete w; }
extern "C" void ranges(World *w, const Vec *o, const Vec *ray, int n, float *out) {
#pragma omp parallel for schedule(dynamic, 128)
    for (int i = 0; i < n; i++)
        out[i] = w->trace(*o, ray[i]);
}
extern "C" void rotating_ranges(World *w, const Vec *origins, const Vec *ray, float *out) {
#pragma omp parallel for schedule(dynamic, 128)
    for (int i = 0; i < 48000; i++)
        out[i] = w->trace(origins[i % 1200], ray[i]);
}
// No filter state is shared with the driving process. Return the delayed raw
// message before any motion compensation or quality admission.
extern "C" void *new_receiver() { return new pix::Receiver; }
extern "C" void free_receiver(pix::Receiver *r) { delete r; }
extern "C" void receive_fix(pix::Receiver *r, int tick, const double *p, double *out) {
    autoracer::localization::Observer empty;
    r->step(tick, {p[0], p[1], p[2]}, p[3], p[4], empty, true);
    out[0] = r->stamp;
    out[1] = r->quality;
    out[2] = r->measured.x;
    out[3] = r->measured.y;
}
