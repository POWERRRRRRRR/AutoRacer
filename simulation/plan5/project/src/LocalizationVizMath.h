#ifndef LOCALIZATION_VIZ_MATH_H
#define LOCALIZATION_VIZ_MATH_H

#include <algorithm>
#include <cstddef>
#include <cmath>

namespace localization_viz {

inline std::size_t UniformSampleIndex(
    std::size_t sample_index,
    std::size_t sample_count,
    std::size_t source_count)
{
    if (sample_count == 0 || source_count == 0) {
        return 0;
    }
    const std::size_t index =
        ((2 * sample_index + 1) * source_count) / (2 * sample_count);
    return std::min(index, source_count - 1);
}

struct Vec3 {
    double x;
    double y;
    double z;
};

struct Quaternion {
    double x;
    double y;
    double z;
    double w;
};

struct Mat3 {
    double v[3][3];
};

struct Rpy {
    double roll;
    double pitch;
    double yaw;
};

struct RelativePose {
    Vec3 model_position;
    Rpy model_rpy;
    Vec3 estimated_base_position;
};

inline bool IsFinite(const Vec3 &value)
{
    return std::isfinite(value.x) && std::isfinite(value.y) && std::isfinite(value.z);
}

inline bool NormalizeQuaternion(Quaternion *q)
{
    if (q == nullptr || !std::isfinite(q->x) || !std::isfinite(q->y) ||
        !std::isfinite(q->z) || !std::isfinite(q->w)) {
        return false;
    }
    const double norm = std::sqrt(q->x * q->x + q->y * q->y +
                                  q->z * q->z + q->w * q->w);
    if (!std::isfinite(norm) || norm < 1e-9) {
        return false;
    }
    q->x /= norm;
    q->y /= norm;
    q->z /= norm;
    q->w /= norm;
    return true;
}

inline Mat3 RotationFromQuaternion(Quaternion q)
{
    NormalizeQuaternion(&q);
    const double xx = q.x * q.x;
    const double yy = q.y * q.y;
    const double zz = q.z * q.z;
    const double xy = q.x * q.y;
    const double xz = q.x * q.z;
    const double yz = q.y * q.z;
    const double wx = q.w * q.x;
    const double wy = q.w * q.y;
    const double wz = q.w * q.z;
    return {{{1.0 - 2.0 * (yy + zz), 2.0 * (xy - wz), 2.0 * (xz + wy)},
             {2.0 * (xy + wz), 1.0 - 2.0 * (xx + zz), 2.0 * (yz - wx)},
             {2.0 * (xz - wy), 2.0 * (yz + wx), 1.0 - 2.0 * (xx + yy)}}};
}

inline Vec3 Rotate(const Mat3 &rotation, const Vec3 &point)
{
    return {
        rotation.v[0][0] * point.x + rotation.v[0][1] * point.y + rotation.v[0][2] * point.z,
        rotation.v[1][0] * point.x + rotation.v[1][1] * point.y + rotation.v[1][2] * point.z,
        rotation.v[2][0] * point.x + rotation.v[2][1] * point.y + rotation.v[2][2] * point.z,
    };
}

inline Vec3 RotateTranspose(const Mat3 &rotation, const Vec3 &point)
{
    return {
        rotation.v[0][0] * point.x + rotation.v[1][0] * point.y + rotation.v[2][0] * point.z,
        rotation.v[0][1] * point.x + rotation.v[1][1] * point.y + rotation.v[2][1] * point.z,
        rotation.v[0][2] * point.x + rotation.v[1][2] * point.y + rotation.v[2][2] * point.z,
    };
}

inline Mat3 TransposeMultiply(const Mat3 &left, const Mat3 &right)
{
    Mat3 result{};
    for (int row = 0; row < 3; ++row) {
        for (int column = 0; column < 3; ++column) {
            result.v[row][column] =
                left.v[0][row] * right.v[0][column] +
                left.v[1][row] * right.v[1][column] +
                left.v[2][row] * right.v[2][column];
        }
    }
    return result;
}

inline Rpy RpyFromRotation(const Mat3 &rotation)
{
    const double sin_pitch = std::clamp(-rotation.v[2][0], -1.0, 1.0);
    Rpy result{};
    result.pitch = std::asin(sin_pitch);
    if (std::abs(std::cos(result.pitch)) > 1e-8) {
        result.roll = std::atan2(rotation.v[2][1], rotation.v[2][2]);
        result.yaw = std::atan2(rotation.v[1][0], rotation.v[0][0]);
    } else {
        result.roll = 0.0;
        result.yaw = std::atan2(-rotation.v[0][1], rotation.v[1][1]);
    }
    return result;
}

inline double NormalizeAngle(double angle)
{
    return std::atan2(std::sin(angle), std::cos(angle));
}

inline double YawFromQuaternion(const Quaternion &q)
{
    return RpyFromRotation(RotationFromQuaternion(q)).yaw;
}

inline bool ComputeRelativeModelPose(
    const Vec3 &truth_model_position_map,
    const Mat3 &truth_model_rotation_map,
    const Vec3 &estimated_base_position_map,
    Quaternion estimated_base_orientation_map,
    const Vec3 &model_to_base_translation,
    RelativePose *result)
{
    if (result == nullptr || !IsFinite(truth_model_position_map) ||
        !IsFinite(estimated_base_position_map) || !IsFinite(model_to_base_translation) ||
        !NormalizeQuaternion(&estimated_base_orientation_map)) {
        return false;
    }
    for (int row = 0; row < 3; ++row) {
        for (int column = 0; column < 3; ++column) {
            if (!std::isfinite(truth_model_rotation_map.v[row][column])) {
                return false;
            }
        }
    }

    const Mat3 estimated_rotation_map = RotationFromQuaternion(estimated_base_orientation_map);
    const Vec3 rotated_model_to_base = Rotate(estimated_rotation_map, model_to_base_translation);
    const Vec3 estimated_model_position_map = {
        estimated_base_position_map.x - rotated_model_to_base.x,
        estimated_base_position_map.y - rotated_model_to_base.y,
        estimated_base_position_map.z - rotated_model_to_base.z,
    };
    const Vec3 model_delta_map = {
        estimated_model_position_map.x - truth_model_position_map.x,
        estimated_model_position_map.y - truth_model_position_map.y,
        estimated_model_position_map.z - truth_model_position_map.z,
    };
    const Vec3 base_delta_map = {
        estimated_base_position_map.x - truth_model_position_map.x,
        estimated_base_position_map.y - truth_model_position_map.y,
        estimated_base_position_map.z - truth_model_position_map.z,
    };

    result->model_position = RotateTranspose(truth_model_rotation_map, model_delta_map);
    result->estimated_base_position = RotateTranspose(truth_model_rotation_map, base_delta_map);
    result->model_rpy = RpyFromRotation(
        TransposeMultiply(truth_model_rotation_map, estimated_rotation_map));
    return IsFinite(result->model_position) && IsFinite(result->estimated_base_position) &&
           std::isfinite(result->model_rpy.roll) && std::isfinite(result->model_rpy.pitch) &&
           std::isfinite(result->model_rpy.yaw);
}

}  // namespace localization_viz

#endif
