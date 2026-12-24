// Sensor-only 50 Hz estimator and tracking step. An instance owns all state
// and calibration. Transport adapters own serialization, clocks and actuation.
#pragma once
#include <autoracer_localization/selection.hpp>
#include "tracking.hpp"
#include <optional>
#include <utility>

namespace autoracer::control {
enum class PoseMode { Fused, DirectScan, ScanMotion };
using Coefficients = std::array<double, 5>;
struct FeedbackOptions {
    TrackingOptions tracking{};
    PoseMode mode = PoseMode::Fused;
    bool manual_seed = false, check_motion = true, refined_anchor = false;
    int max_fix_age = 8;
    double lidar_sigma = .06, yaw_sigma = .1;
    std::optional<Coefficients> response, slow, nominal_slip, slow_slip;
};

struct Observation {
    double speed = 0., yaw_rate = 0.;
    // Stamps are acquisition ticks. -1 denotes an absent measurement.
    int fix_stamp = -1, scan_stamp = -1;
    localization::Fix satellite{}, scan{}, refinement{};
};

struct FeedbackResult {
    localization::Pose pose{};
    bool started = false, stopped = false;
    std::size_t index = 0;
    Request request{};
    int updated = -1;
    localization::Fix aligned_fix{};
    int dual = 0, rejected = 0;
    bool used_fix = false, used_scan = false;
    int fix_fault = 0, scan_fault = 0;
};

class Feedback {
    const FeedbackOptions config_;
    const std::vector<Point> route_;
    Tracker tracker_;
    localization::Selection filter_;
    localization::Motion motion_{};
    localization::Pose increment_{};
    std::array<localization::Packet, 16> history_{};
    double command_ = 0., stop_boost_ = -1.;
    int last_fix_ = -1, last_scan_ = -1, next_ = 0, support_ = -1;

public:
    explicit Feedback(std::vector<Point> path, FeedbackOptions config = {})
        : config_(config), route_(std::move(path)), tracker_(route_, config_.tracking),
          filter_(config_.lidar_sigma, config_.yaw_sigma, 0.) {
        if (config_.max_fix_age < 0 || config_.max_fix_age >= static_cast<int>(history_.size()) ||
            (config_.slow && !config_.response) ||
            config_.nominal_slip.has_value() != config_.slow_slip.has_value() ||
            !(config_.lidar_sigma > 0. && std::isfinite(config_.lidar_sigma)) ||
            !(config_.yaw_sigma > 0. && std::isfinite(config_.yaw_sigma)))
            throw std::invalid_argument("Invalid feedback configuration");
        filter_.integrity = true;
        filter_.check_motion = config_.check_motion;
        filter_.direct_ndt = config_.mode != PoseMode::Fused;
        filter_.refined_anchor = config_.refined_anchor;
        if (config_.response)
            motion_.response_model = config_.response->data();
        if (config_.slow)
            motion_.slow_model = config_.slow->data();
        if (config_.nominal_slip) {
            motion_.nominal_slip = config_.nominal_slip->data();
            motion_.slow_slip = config_.slow_slip->data();
        }
    }
    // Motion and tracker hold views into owned configuration and path.
    Feedback(const Feedback &) = delete;
    Feedback &operator=(const Feedback &) = delete;

    // A nonzero status rejects the frame. No output command may be applied.
    int step(int tick, const Observation &m, FeedbackResult &out) {
        auto &o = filter_;
        const int stamp = m.fix_stamp, scan_stamp = m.scan_stamp;
        const double v = m.speed, rate = m.yaw_rate;
        if (config_.manual_seed && stamp != -1)
            return -7;
        if (o.direct_ndt && (m.refinement.valid || (tick >= 3 && stamp != -1)))
            return -6;
        if (tick != next_ || !std::isfinite(v) || !std::isfinite(rate))
            return -1;
        if (stamp > tick || stamp < -1)
            return -2;
        if (scan_stamp > tick || scan_stamp < -1 || m.scan.valid != (scan_stamp >= 0))
            return -4;
        ++next_;
        o.used_fix = o.used_scan = false;
        o.scan_fault = o.fix_fault = 0;
        o.refined = m.refinement.valid;
        o.refinement = m.refinement.p;
        motion_.observe(v, rate, command_);
        const auto previous = o.last_scan;
        if (config_.mode == PoseMode::ScanMotion) {
            // Localization uses accepted scan increments alone. Control still
            // receives measured wheel speed and yaw rate.
            o.pose.x += increment_.x;
            o.pose.y += increment_.y;
            o.pose.a = localization::wrap(o.pose.a + increment_.a);
            o.odo = o.pose;
        } else if (tick) {
            o.advance(v, rate, motion_);
        }
        history_[tick % history_.size()] = {tick, o.odo, {o.pose, false}, {}};
        localization::Fix gnss{}, lidar{};
        if (stamp > last_fix_) {
            last_fix_ = stamp;
            if (o.started && m.satellite.valid && tick - stamp <= config_.max_fix_age) {
                const auto &h = history_[stamp % history_.size()];
                if (h.stamp == stamp) {
                    auto p = m.satellite.p;
                    p.a = h.gnss.p.a;
                    gnss = {o.propagate(h, p), true};
                }
            }
        }
        if (scan_stamp > last_scan_) {
            last_scan_ = scan_stamp;
            if (tick - scan_stamp <= config_.max_fix_age) {
                const auto &past = history_[scan_stamp % history_.size()];
                if (past.stamp != scan_stamp)
                    return -5;
                lidar = m.scan;
                if (scan_stamp != tick) {
                    lidar.p = o.propagate(past, lidar.p);
                    if (o.refined) {
                        o.refinement.a = m.scan.p.a;
                        o.refinement = o.propagate(past, o.refinement);
                    }
                }
            }
        }
        if (lidar.valid || gnss.valid)
            o.update(tick, {tick, o.odo, gnss, lidar}, true);
        if (config_.mode == PoseMode::ScanMotion && o.used_scan) {
            if (previous.stamp >= 0) {
                const double dt = tick - previous.stamp;
                increment_ = {(o.pose.x - previous.lidar.p.x) / dt,
                              (o.pose.y - previous.lidar.p.y) / dt,
                              localization::wrap(o.pose.a - previous.lidar.p.a) / dt};
            }
            o.last_scan.odo = o.odo = o.pose;
        }
        // Late packets do not restart the 320 ms watchdog on delivery.
        if (o.used_fix)
            support_ = std::max(support_, stamp);
        if (o.used_scan)
            support_ = std::max(support_, scan_stamp);
        const int updated = o.accepted;
        o.accepted = support_;
        if (o.started || tick >= 100 || std::abs(v) >= .2)
            o.deadline(tick);
        o.accepted = updated;

        Request u{0, .55, 0};
        if (o.started) {
            Response response;
            if (motion_.response_model)
                response.identify(motion_);
            response.weight = motion_.weight;
            u = tracker_.step(o.pose.x, o.pose.y, o.pose.a, v, rate, o.stop, tick - support_, response);
        }
        if (o.stop) {
            // Retain the braking requirement at first detection. Reduced wheel
            // speed under braking must not erase the original request.
            if (stop_boost_ < 0.) {
                const double remaining = std::max(1., 40. - .52 * std::abs(v));
                const double required = v * v / (2. * remaining);
                stop_boost_ = std::clamp((required - 2.8) / 4.8, 0., .30);
            }
            const double reserve = std::clamp((4.5 - std::abs(v * rate)) / 2.5, 0., 1.);
            u.brake = std::min(1., u.brake + stop_boost_ * reserve);
        }
        if (tracker_.lost || o.stop)
            u = {0, std::max(.55, u.brake), u.curvature};
        command_ = u.curvature;
        if (!localization::finite(o.pose) || !localization::finite(gnss.p) ||
            !std::isfinite(u.gas) || !std::isfinite(u.brake) || !std::isfinite(u.curvature))
            return -3;
        out = {o.pose, o.started, o.stop || tracker_.lost, tracker_.i, u, o.accepted, gnss,
               o.dual, o.reject, o.used_fix, o.used_scan, o.fix_fault, o.scan_fault};
        return 0;
    }
};
} // namespace autoracer::control
