// Ordered planar control reference. The route owner specifies the expected count.
#pragma once
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <cstdlib>
#include <fstream>
#include <string>
#include <vector>

namespace autoracer::control {
struct Point {
    double x, y, speed, grade, angle, correction;
};

inline std::vector<Point> read_reference(const char *file, std::size_t rows, bool learning = false) {
    if (!file || rows < 2)
        throw std::invalid_argument("A reference needs at least two samples");
    std::ifstream input(file);
    std::string header = "east_m,north_m,target_mps,grade_dz_ds";
    if (learning)
        header += ",curvature_correction_per_m";
    std::string row;
    const auto reject = [file]() {
        throw std::invalid_argument(std::string("Invalid reference CSV ") + file);
    };
    if (!std::getline(input, row) || row != header)
        reject();
    std::vector<Point> path;
    path.reserve(rows);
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
        if (start != row.c_str() + row.size() || p.speed < 0 || path.size() >= rows)
            reject();
        if (!path.empty() && path.back().x == p.x && path.back().y == p.y)
            reject();
        path.push_back(p);
    }
    if (!input.eof() || input.bad() || path.size() != rows)
        reject();
    for (size_t i = 0; i < path.size(); ++i) {
        const auto &a = path[i == 0 ? 0 : i - 1], &b = path[std::min(i + 1, path.size() - 1)];
        path[i].angle = std::atan2(b.y - a.y, b.x - a.x);
    }
    return path;
}
} // namespace autoracer::control
