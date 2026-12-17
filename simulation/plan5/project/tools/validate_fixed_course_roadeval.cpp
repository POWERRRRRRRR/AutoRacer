#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

#include <Road.h>

namespace {

struct CoursePoint {
    double s;
    double x;
    double y;
    double z;
    double yaw;
    double left_offset;
    double right_offset;
};

std::vector<CoursePoint> LoadCourse(const char *path)
{
    std::ifstream stream(path);
    if (!stream) {
        throw std::runtime_error(std::string("cannot open course: ") + path);
    }
    std::string line;
    std::getline(stream, line);
    std::vector<CoursePoint> points;
    while (std::getline(stream, line)) {
        std::stringstream row(line);
        std::vector<double> values;
        std::string field;
        while (std::getline(row, field, ',')) {
            values.push_back(std::stod(field));
        }
        if (values.size() != 10) {
            throw std::runtime_error("unexpected course.csv row width");
        }
        points.push_back(
            {values[0], values[1], values[2], values[3], values[4], values[6], values[7]});
    }
    if (points.size() < 2) {
        throw std::runtime_error("course has fewer than two points");
    }
    return points;
}

bool IsOnRoad(
    tRoad *road,
    tRoadEval *road_eval,
    const CoursePoint &point,
    double signed_offset)
{
    RoadResetRoadEval(road_eval, road);
    tRoadGeoInExt input{};
    tRoadGeoOutExt output{};
    input.xyz[0] = point.x - std::sin(point.yaw) * signed_offset;
    input.xyz[1] = point.y + std::cos(point.yaw) * signed_offset;
    input.xyz[2] = point.z;
    input.suv[0] = std::cos(point.yaw);
    input.suv[1] = std::sin(point.yaw);
    return RoadGeoEvalExt(road_eval, nullptr, &input, &output) == ROAD_Ok &&
           output.onRoad == RPK_OnRoad;
}

double RoadExtent(
    tRoad *road,
    tRoadEval *road_eval,
    const CoursePoint &point,
    double side)
{
    if (!IsOnRoad(road, road_eval, point, 0.0)) {
        return -1.0;
    }
    double low = 0.0;
    double high = 0.1;
    while (high < 10.0 && IsOnRoad(road, road_eval, point, side * high)) {
        low = high;
        high += 0.1;
    }
    high = std::min(high, 10.0);
    for (int iteration = 0; iteration < 20; ++iteration) {
        const double middle = 0.5 * (low + high);
        if (IsOnRoad(road, road_eval, point, side * middle)) {
            low = middle;
        } else {
            high = middle;
        }
    }
    return low;
}

}  // namespace

int main(int argc, char **argv)
{
    if (argc != 3 && argc != 4) {
        std::cerr
            << "usage: validate_fixed_course_roadeval ROAD.rd5 course.csv "
               "[road_extents.csv]\n";
        return 2;
    }
    try {
        const auto points = LoadCourse(argv[2]);
        tRoad *road = RoadNew();
        if (road == nullptr || RoadReadInfoFile(road, argv[1]) != ROAD_Ok) {
            std::cerr << "failed to load CarMaker road: " << argv[1] << '\n';
            if (road != nullptr) {
                RoadDelete(road);
            }
            return 2;
        }
        tRoadEval *road_eval = RoadNewRoadEval(
            road,
            ROAD_BUMP_NONE,
            ROAD_OT_MIN | ROAD_OT_NUV | ROAD_OT_SUV | ROAD_OT_TUV | ROAD_OT_EXT,
            "fixed_course_validator");
        if (road_eval == nullptr) {
            RoadDelete(road);
            throw std::runtime_error("failed to create RoadEval handle");
        }

        double minimum_clearance = 10.0;
        double minimum_left_extent = 10.0;
        double minimum_right_extent = 10.0;
        double minimum_footprint_margin = 10.0;
        std::size_t failed_centers = 0;
        std::size_t failed_corridors = 0;
        std::size_t failed_footprints = 0;
        std::ofstream extents_stream;
        if (argc == 4) {
            extents_stream.open(argv[3]);
            if (!extents_stream) {
                throw std::runtime_error(
                    std::string("cannot open road extents output: ") + argv[3]);
            }
            extents_stream
                << "index,s,x,y,yaw,center_on_road,left_road_extent,right_road_extent\n"
                << std::setprecision(12);
        }
        constexpr double vehicle_half_width_m = 0.9005;
        for (std::size_t index = 0; index < points.size(); ++index) {
            const auto &point = points[index];
            const bool center_on_road = IsOnRoad(road, road_eval, point, 0.0);
            if (!center_on_road) {
                ++failed_centers;
            }
            const double left_extent = RoadExtent(road, road_eval, point, 1.0);
            const double right_extent = RoadExtent(road, road_eval, point, -1.0);
            if (extents_stream) {
                extents_stream << index << ',' << point.s << ',' << point.x << ','
                               << point.y << ',' << point.yaw << ','
                               << (center_on_road ? 1 : 0) << ',' << left_extent << ','
                               << right_extent << '\n';
            }
            minimum_left_extent = std::min(minimum_left_extent, left_extent);
            minimum_right_extent = std::min(minimum_right_extent, right_extent);
            const double footprint_margin = std::min(
                point.left_offset - vehicle_half_width_m,
                point.right_offset - vehicle_half_width_m);
            minimum_footprint_margin = std::min(
                minimum_footprint_margin, footprint_margin);
            if (footprint_margin < 0.2 - 1e-6) {
                ++failed_footprints;
            }
            if (left_extent < point.left_offset || right_extent < point.right_offset) {
                ++failed_corridors;
            } else {
                minimum_clearance = std::min(
                    minimum_clearance,
                    std::min(
                        left_extent - point.left_offset,
                        right_extent - point.right_offset));
            }
        }

        RoadDeleteRoadEval(road_eval);
        RoadDelete(road);
        const bool pass = failed_centers == 0 && failed_corridors == 0 &&
                          failed_footprints == 0 &&
                          minimum_clearance >= 0.2 - 1e-6;
        std::cout << "{\n"
                  << "  \"status\": \"" << (pass ? "PASS" : "FAIL") << "\",\n"
                  << "  \"point_count\": " << points.size() << ",\n"
                  << "  \"failed_center_points\": " << failed_centers << ",\n"
                  << "  \"failed_corridor_points\": " << failed_corridors << ",\n"
                  << "  \"failed_footprint_points\": " << failed_footprints << ",\n"
                  << "  \"minimum_left_road_extent_m\": " << minimum_left_extent << ",\n"
                  << "  \"minimum_right_road_extent_m\": " << minimum_right_extent << ",\n"
                  << "  \"minimum_outward_clearance_m\": " << minimum_clearance << ",\n"
                  << "  \"minimum_vehicle_footprint_margin_m\": "
                  << minimum_footprint_margin << "\n"
                  << "}\n";
        return pass ? 0 : 1;
    } catch (const std::exception &error) {
        std::cerr << error.what() << '\n';
        return 2;
    }
}
