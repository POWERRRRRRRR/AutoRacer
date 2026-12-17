#include "TM99GnssProfile.h"

#include <nlohmann/json.hpp>

#include <algorithm>
#include <cmath>
#include <fstream>
#include <limits>
#include <stdexcept>

namespace tm99 {
namespace {

double PositiveFinite(const nlohmann::json &value, const char *name)
{
    const double parsed = value.get<double>();
    if (!std::isfinite(parsed) || parsed <= 0.0) {
        throw std::runtime_error(std::string("invalid positive profile field: ") + name);
    }
    return parsed;
}

double NonNegativeFinite(const nlohmann::json &value, const char *name)
{
    const double parsed = value.get<double>();
    if (!std::isfinite(parsed) || parsed < 0.0) {
        throw std::runtime_error(std::string("invalid non-negative profile field: ") + name);
    }
    return parsed;
}

}  // namespace

GnssQualityState ParseGnssQualityState(const std::string &value)
{
    if (value == "FIX") {
        return GnssQualityState::Fix;
    }
    if (value == "FLOAT" || value == "MIXED") {
        return GnssQualityState::Float;
    }
    if (value == "PSRDIFF") {
        return GnssQualityState::PsrDiff;
    }
    if (value == "PROPOGATED") {
        return GnssQualityState::Propagated;
    }
    if (value == "NO_FIX") {
        return GnssQualityState::NoFix;
    }
    throw std::runtime_error("unsupported GNSS profile state: " + value);
}

const char *GnssQualityStateName(GnssQualityState state)
{
    switch (state) {
    case GnssQualityState::Fix:
        return "FIX";
    case GnssQualityState::Float:
        return "FLOAT";
    case GnssQualityState::PsrDiff:
        return "PSRDIFF";
    case GnssQualityState::Propagated:
        return "PROPOGATED";
    case GnssQualityState::NoFix:
        return "NO_FIX";
    }
    return "NO_FIX";
}

GnssQualityProfile GnssQualityProfile::Load(const std::string &path)
{
    std::ifstream stream(path);
    if (!stream) {
        throw std::runtime_error("failed to open GNSS quality profile: " + path);
    }
    nlohmann::json root;
    stream >> root;
    const std::string contract = root.at("contract").get<std::string>();
    if (
        contract != "TM99_PLAN5_GNSS_QUALITY_PROFILE_10M_V1" &&
        contract != "TM99_EMPIRICAL_GNSS_QUALITY_PROFILE_V2") {
        throw std::runtime_error("unexpected GNSS quality profile contract");
    }

    GnssQualityProfile profile;
    profile.route_length_m_ = PositiveFinite(root.at("route").at("length_m"), "route.length_m");
    profile.bin_size_m_ = PositiveFinite(root.at("route").at("bin_size_m"), "route.bin_size_m");
    const std::size_t declared_count = root.at("route").at("bin_count").get<std::size_t>();
    const char *source_key =
        contract == "TM99_PLAN5_GNSS_QUALITY_PROFILE_10M_V1" ?
        "ledger_snapshot" : "profile_source";
    profile.source_sha256_ =
        root.at("inputs").at(source_key).at("sha256").get<std::string>();

    const auto &bins = root.at("bins");
    if (!bins.is_array() || bins.size() != declared_count || bins.empty()) {
        throw std::runtime_error("GNSS quality profile bin population mismatch");
    }
    profile.bins_.reserve(bins.size());
    double expected_start_m = 0.0;
    for (std::size_t index = 0; index < bins.size(); ++index) {
        const auto &item = bins.at(index);
        GnssProfileBin bin;
        bin.route_bin = item.at("route_bin").get<std::size_t>();
        bin.route_start_m =
            NonNegativeFinite(item.at("route_start_m"), "route_start_m");
        bin.route_end_m = PositiveFinite(item.at("route_end_m"), "route_end_m");
        bin.state = ParseGnssQualityState(
            item.at("conservative_status").get<std::string>());
        bin.position_update_available =
            item.at("position_update_available").get<bool>();
        bin.sigma_x_m = PositiveFinite(item.at("sigma_x_m"), "sigma_x_m");
        bin.sigma_y_m = PositiveFinite(item.at("sigma_y_m"), "sigma_y_m");
        bin.sigma_z_m = PositiveFinite(item.at("sigma_z_m"), "sigma_z_m");
        bin.sigma_yaw_rad =
            PositiveFinite(item.at("sigma_yaw_rad"), "sigma_yaw_rad");
        bin.white_sigma_x_m =
            NonNegativeFinite(item.at("white_sigma_x_m"), "white_sigma_x_m");
        bin.white_sigma_y_m =
            NonNegativeFinite(item.at("white_sigma_y_m"), "white_sigma_y_m");
        bin.white_sigma_z_m =
            NonNegativeFinite(item.at("white_sigma_z_m"), "white_sigma_z_m");
        bin.white_sigma_yaw_rad = NonNegativeFinite(
            item.at("white_sigma_yaw_rad"), "white_sigma_yaw_rad");
        bin.bias_sigma_x_m =
            NonNegativeFinite(item.at("bias_sigma_x_m"), "bias_sigma_x_m");
        bin.bias_sigma_y_m =
            NonNegativeFinite(item.at("bias_sigma_y_m"), "bias_sigma_y_m");
        bin.bias_sigma_z_m =
            NonNegativeFinite(item.at("bias_sigma_z_m"), "bias_sigma_z_m");
        bin.bias_sigma_yaw_rad = NonNegativeFinite(
            item.at("bias_sigma_yaw_rad"), "bias_sigma_yaw_rad");
        bin.bias_tau_sec =
            PositiveFinite(item.at("bias_tau_sec"), "bias_tau_sec");
        bin.timestamp_delay_sec =
            contract == "TM99_EMPIRICAL_GNSS_QUALITY_PROFILE_V2" ?
            NonNegativeFinite(
                item.at("timestamp_delay_sec"), "timestamp_delay_sec") :
            0.0;

        if (
            bin.route_bin != index ||
            std::abs(bin.route_start_m - expected_start_m) > 1.0e-6 ||
            bin.route_end_m <= bin.route_start_m ||
            bin.route_end_m > profile.route_length_m_ + 1.0e-6) {
            throw std::runtime_error("GNSS quality profile has a gap or invalid bin");
        }
        const bool state_allows_update =
            bin.state != GnssQualityState::Propagated &&
            bin.state != GnssQualityState::NoFix;
        if (bin.position_update_available != state_allows_update) {
            throw std::runtime_error("GNSS state/update semantics mismatch");
        }
        expected_start_m = bin.route_end_m;
        profile.bins_.push_back(bin);
    }
    if (std::abs(expected_start_m - profile.route_length_m_) > 1.0e-6) {
        throw std::runtime_error("GNSS quality profile does not cover the route");
    }
    return profile;
}

const GnssProfileBin &GnssQualityProfile::lookup(double route_progress_m) const
{
    if (bins_.empty() || !std::isfinite(route_progress_m)) {
        throw std::runtime_error("invalid route progress for GNSS profile lookup");
    }
    const double clamped =
        std::clamp(route_progress_m, 0.0, std::nextafter(route_length_m_, 0.0));
    const std::size_t index = std::min(
        static_cast<std::size_t>(clamped / bin_size_m_), bins_.size() - 1);
    const GnssProfileBin &bin = bins_.at(index);
    if (clamped < bin.route_start_m || clamped >= bin.route_end_m) {
        throw std::runtime_error("GNSS quality profile lookup contract mismatch");
    }
    return bin;
}

double GnssQualityProfile::routeLengthM() const
{
    return route_length_m_;
}

std::size_t GnssQualityProfile::binCount() const
{
    return bins_.size();
}

const std::string &GnssQualityProfile::sourceSha256() const
{
    return source_sha256_;
}

}  // namespace tm99
