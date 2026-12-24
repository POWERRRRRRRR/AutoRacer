// Station x lateral profiles, separated by traversal and by training/holdout.
// Input consists of the existing deskewed scans and their per-frame shifts.
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace {
struct Point {
    float x, y, z, i;
};
struct Section {
    double x, y, z, tx, ty, bank, grade;
};
struct Cell {
    float n = 0, intensity = 0, level = 0, wall = 0, low = 0, high = 0;
    float zsum = 0, z2 = 0, bright = 0, peak = 0;
};
constexpr int N = 42663, W = 320;
static_assert(sizeof(Point) == 16 && sizeof(Cell) == 40);
} // namespace
int main(int argc, char **argv) {
    if (argc != 2)
        throw std::runtime_error("input directory required");
    std::ifstream file("ribbon.bin", std::ios::binary);
    std::vector<Section> road(N);
    if (!file.read((char *)road.data(), N * sizeof(Section)) || file.peek() != EOF)
        throw std::runtime_error("invalid axis");
    for (auto key : {"uphill", "downhill"}) {
        std::string base = std::string(argv[1]) + "/" + key;
        std::ifstream in(base + ".f32", std::ios::binary), meta(base + ".frames");
        std::vector<Cell> cells[2];
        for (auto &c : cells)
            c.resize(((N + 3) / 4) * W);
        int start, n, held;
        double dx, dy, dz, x0, y0, z0;
        std::vector<Point> points;
        while (meta >> start >> n >> held >> dx >> dy >> dz >> x0 >> y0 >> z0) {
            if (start < 0 || start >= N || n <= 0 || n > 180000 || (held != 0 && held != 1))
                throw std::runtime_error("invalid scan");
            points.resize(n);
            if (!in.read((char *)points.data(), n * sizeof(Point)))
                throw std::runtime_error("short scan");
            auto &grid = cells[held];
            for (int j = 0; j < n; j += 2) {
                const Point &p = points[j];
                double x = p.x + dx, y = p.y + dy, z = p.z + dz;
                if (z > z0 + .4 || z < z0 - 4.6 || (x - x0) * (x - x0) + (y - y0) * (y - y0) > 225.)
                    continue;
                auto distance = [&](int i) {
                    auto &a = road[i];
                    return (x - a.x) * (x - a.x) + (y - a.y) * (y - a.y) + .5 * (z - a.z) * (z - a.z);
                };
                int k = start;
                double d = distance(k);
                for (int i = std::max(0, start - 88); i < std::min(N, start + 89); i += 12) {
                    double v = distance(i);
                    if (v < d) {
                        d = v;
                        k = i;
                    }
                }
                for (int step : {4, 2, 1}) {
                    int prev = k;
                    for (int i : {prev - step, prev + step})
                        if (i >= 0 && i < N) {
                            double v = distance(i);
                            if (v < d) {
                                d = v;
                                k = i;
                            }
                        }
                }
                auto &a = road[k];
                double along = (x - a.x) * a.tx + (y - a.y) * a.ty;
                double lat = (y - a.y) * a.tx - (x - a.x) * a.ty;
                double h = z - a.z - a.bank * lat - a.grade * along;
                if (lat < -6 || lat >= 10 || fabs(along) > .42 || h < -1.1 || h > 1.7 ||
                    !std::isfinite(lat + h + p.i))
                    continue;
                auto &b = grid[k / 4 * W + int((lat + 6) * 20)];
                b.n++;
                if (h > .24)
                    b.wall++;
                if (h < -.12)
                    b.low++;
                if (h > .09)
                    b.high++;
                if (fabs(h) < .35) {
                    b.zsum += h;
                    b.z2 += h * h;
                }
                if (fabs(h) < .14) {
                    b.level++;
                    b.intensity += p.i;
                    b.peak = std::max(b.peak, p.i);
                    if (p.i >= 35)
                        b.bright++;
                }
            }
        }
        if (!meta.eof() || !in || in.peek() != EOF)
            throw std::runtime_error("frame count mismatch");
        for (int i = 0; i < 2; ++i) {
            std::ofstream out(std::string(key) + (i ? ".held" : ".train"), std::ios::binary);
            if (!out.write((char *)cells[i].data(), cells[i].size() * sizeof(Cell)))
                throw std::runtime_error("short grid");
        }
    }
}
