#ifndef TM99_GNSS_PROFILE_H
#define TM99_GNSS_PROFILE_H

#include <cstddef>
#include <string>
#include <vector>

namespace tm99 {

enum class GnssQualityState {
    Fix,
    Float,
    PsrDiff,
    Propagated,
    NoFix,
};

struct GnssProfileBin {
    std::size_t route_bin = 0;
    double route_start_m = 0.0;
    double route_end_m = 0.0;
    GnssQualityState state = GnssQualityState::NoFix;
    bool position_update_available = false;
    double sigma_x_m = 0.0;
    double sigma_y_m = 0.0;
    double sigma_z_m = 0.0;
    double sigma_yaw_rad = 0.0;
    double white_sigma_x_m = 0.0;
    double white_sigma_y_m = 0.0;
    double white_sigma_z_m = 0.0;
    double white_sigma_yaw_rad = 0.0;
    double bias_sigma_x_m = 0.0;
    double bias_sigma_y_m = 0.0;
    double bias_sigma_z_m = 0.0;
    double bias_sigma_yaw_rad = 0.0;
    double bias_tau_sec = 0.0;
    double timestamp_delay_sec = 0.0;
};

class GnssQualityProfile {
public:
    static GnssQualityProfile Load(const std::string &path);

    const GnssProfileBin &lookup(double route_progress_m) const;
    double routeLengthM() const;
    std::size_t binCount() const;
    const std::string &sourceSha256() const;

private:
    double route_length_m_ = 0.0;
    double bin_size_m_ = 0.0;
    std::string source_sha256_;
    std::vector<GnssProfileBin> bins_;
};

GnssQualityState ParseGnssQualityState(const std::string &value);
const char *GnssQualityStateName(GnssQualityState state);

}  // namespace tm99

#endif  // TM99_GNSS_PROFILE_H
