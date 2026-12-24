// Shared by the CarMaker driver, sensor feedback and isolated command replay.
#pragma once
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <string>
#include <vector>

namespace pix {
struct Point {
    double x, y, speed, grade, angle, correction;
};

inline std::vector<Point> load(bool learning, const char *file = "reference.csv") {
    std::ifstream input(file);
    std::string header = "east_m,north_m,target_mps,grade_dz_ds";
    if (learning)
        header += ",curvature_correction_per_m";
    std::string row;
    const auto reject = [&]() {
        std::fprintf(stderr, "Invalid TM99 CSV %s\n", file);
        std::abort();
    };
    if (!std::getline(input, row) || row != header)
        reject();
    std::vector<Point> path;
    path.reserve(21305);
    while (std::getline(input, row)) {
        Point p{};
        double *fields[] = {&p.x, &p.y, &p.speed, &p.grade, &p.correction};
        const char *start = row.c_str();
        for (int i = 0; i < (learning ? 5 : 4); ++i) {
            if (i && *start++ != ',')
                reject();
            char *end;
            *fields[i] = std::strtod(start, &end);
            if (end == start || !std::isfinite(*fields[i]))
                reject();
            start = end;
        }
        if (start != row.c_str() + row.size() || p.speed < 0 || path.size() >= 21305)
            reject();
        path.push_back(p);
    }
    if (!input.eof() || input.bad() || path.size() != 21305)
        reject();
    for (size_t i = 0; i < path.size(); ++i) {
        const auto &a = path[i == 0 ? 0 : i - 1], &b = path[std::min(i + 1, path.size() - 1)];
        path[i].angle = std::atan2(b.y - a.y, b.x - a.x);
    }
    return path;
}
} // namespace pix
