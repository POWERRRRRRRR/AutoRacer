// Fixed 50 Hz planar estimator for synchronized motion and pose inputs.
// The caller provides timestamp validation, a calibrated motion model and a
// fresh per-session state. No map, route, simulator or command publisher.
#pragma once
#include <algorithm>
#include <cmath>

namespace autoracer::localization {
// Recursively fit one bounded mixture coefficient from previous commands and
// measured changes in yaw rate / speed. No scenario, position or map index.
struct Motion {
    const double *response_model = nullptr, *slow_model = nullptr;
    const double *nominal_slip = nullptr, *slow_slip = nullptr;
    double numerator = 0., energy = .001, weight = 0., previous = 0.;
    bool valid = false;
    double operator[](int i) const {
        if (!slow_model)
            return response_model[i];
        return response_model[i] + weight * (slow_model[i] - response_model[i]);
    }
    void observe(double v, double rate, double command) {
        if (!response_model || !slow_model ||
            !(v > 4. && v < 18. && std::isfinite(rate) && std::isfinite(command))) {
            valid = false;
            return;
        }
        double current = rate / v, derivative = (current - previous) / .02;
        if (valid && std::abs(derivative) < .30 && std::abs(current) < .15) {
            auto inverse = [&](const double *p) {
                return previous * (1. + p[0] * v * v) + derivative * (p[1] + p[2] * v);
            };
            double base = inverse(response_model);
            double change = inverse(slow_model) - base;
            numerator = .999 * numerator + change * (command - base);
            energy = .999 * energy + change * change;
            if (energy > .0004)
                weight += .02 * (std::clamp(numerator / energy, 0., 1.) - weight);
        }
        previous = current;
        valid = true;
    }
};
struct Pose {
    double x = 0., y = 0., a = 0.;
};
struct Fix {
    Pose p{};
    bool valid = false;
};
struct Packet {
    int stamp = -1;
    Pose odo{};
    Fix gnss{}, lidar{};
};
inline double wrap(double a) { return std::remainder(a, 2 * M_PI); }
inline double distance(Pose p, Pose q) { return std::hypot(p.x - q.x, p.y - q.y); }
inline bool finite(Pose p) { return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.a); }
inline Pose shift(Pose p, double lateral, double along, double yaw) {
    return {p.x + along * std::cos(p.a) - lateral * std::sin(p.a),
            p.y + along * std::sin(p.a) + lateral * std::cos(p.a), wrap(p.a + yaw)};
}
// Measurement acceptance is independent of the event generator. No access
// to ground truth, fault ID, path or simulator pose inside the filter.
struct Observer {
    bool innovation_enabled = true, resilient = true;
    bool check_motion = false;
    Packet last_scan{};
    Pose pose{}, odo{};
    int last = -1, accepted = -1, count = 0, late = 0, reject = 0, single = 0, dual = 0, coast = 0;
    int max_age = 0, first_stop = -1;
    bool started = false, stop = false;
    double forward = 0., previous_k = 0., dk = 0.;
    void advance(double v, double rate, const Motion &response) {
        if (!std::isfinite(v) || !std::isfinite(rate)) {
            stop = true;
            return;
        }
        const double da = rate * .02;
        forward = v;
        const double coeff =
            response.response_model ? response[3] + response[4] * v * v : .34 - .0085 * v * v;
        const double curvature = rate / std::max(2., v);
        double slip = coeff * curvature;
        if (response.nominal_slip && response.slow_slip) {
            // Causal rate estimate. Keep the low speed model below the fit range.
            dk += .4 * (std::clamp((curvature - previous_k) / .02, -.4, .4) - dk);
            previous_k = curvature;
            const auto estimate = [&](const double *p) {
                return curvature * (p[0] + p[1] * v * v) + dk * (p[2] + v * (p[3] + v * p[4]));
            };
            double adaptive = (1. - response.weight) * estimate(response.nominal_slip) +
                              response.weight * estimate(response.slow_slip);
            slip += std::clamp((v - 3.) / 2., 0., 1.) * (adaptive - slip);
        }
        const double beta = std::clamp(slip, -.09, .09);
        for (auto p : {&pose, &odo}) {
            const double a = p->a + da * .5 + beta;
            p->x += .02 * v * std::cos(a);
            p->y += .02 * v * std::sin(a);
            p->a = wrap(p->a + da);
        }
    }
    Pose propagate(const Packet &m, Pose p) const {
        double dx = odo.x - m.odo.x, dy = odo.y - m.odo.y, r = p.a - m.odo.a;
        return {p.x + std::cos(r) * dx - std::sin(r) * dy, p.y + std::sin(r) * dx + std::cos(r) * dy,
                wrap(p.a + odo.a - m.odo.a)};
    }
    double disagreement = 0.;
    int last_dual = -1;
    // Diagonal innovation covariance in vehicle axes. Use relative likelihoods
    // only for a dual update. A persistent single source must still bound drift.
    double innovation(Pose p) const {
        const double dx = p.x - pose.x, dy = p.y - pose.y;
        const double along = (dx * std::cos(pose.a) + dy * std::sin(pose.a)) / .11;
        const double lateral = (dy * std::cos(pose.a) - dx * std::sin(pose.a)) / .065;
        const double angle = wrap(p.a - pose.a) / .012;
        return along * along + lateral * lateral + angle * angle;
    }
    // Transport the last accepted scan with odometry. Large longitudinal
    // uncertainty on a straight does not imply a lateral discontinuity.
    bool lateral_jump(int tick, Pose measurement) const {
        if (last_scan.stamp < 0 || tick - last_scan.stamp > 16)
            return false;
        const Pose expected = propagate(last_scan, last_scan.lidar.p);
        const double dy = (measurement.y - expected.y) * std::cos(pose.a) -
                          (measurement.x - expected.x) * std::sin(pose.a);
        return std::abs(dy) > .17;
    }
    void update(int tick, const Packet &m, bool guard) {
        if (stop)
            return;
        ++count;
        if (m.stamp < 0 || m.stamp > tick || m.stamp <= last || (guard && tick - m.stamp > 8)) {
            ++late;
            return;
        }
        last = m.stamp;
        auto accept = [&](Fix fix) {
            if (!fix.valid)
                return Fix{};
            if (!finite(fix.p)) {
                ++reject;
                return Fix{};
            }
            if (guard) {
                fix.p = propagate(m, fix.p);
                if (started &&
                    (distance(fix.p, pose) > .48 || std::abs(wrap(fix.p.a - pose.a)) > .055)) {
                    ++reject;
                    return Fix{};
                }
            }
            return fix;
        };
        Fix l = accept(m.lidar), g = accept(m.gnss);
        // Independent check against the last accepted scan transported with
        // odometry. Do not reset the anchor or the deadline on a rejected fix.
        if (check_motion && guard && l.valid && !g.valid && lateral_jump(tick, l.p)) {
            ++reject;
            l.valid = false;
        }
        if (!l.valid && !g.valid)
            return;
        const Pose raw_g = g.p;
        if (innovation_enabled) {
            // Low-frequency cross-track disagreement can be a correlated offset.
            // Estimate only from earlier, mutually accepted pairs. Never correct
            // a rejected fix or extend the deadline after losing a sensor.
            if (guard && started && g.valid && l.valid && last_dual >= 0 && tick - last_dual <= 10)
                g.p = shift(g.p, -std::clamp(disagreement, -.14, .14), 0., 0.);
        }
        if (guard && g.valid && l.valid &&
            (distance(l.p, raw_g) > .30 || std::abs(wrap(l.p.a - g.p.a)) > .035)) {
            ++reject;
            if (!started)
                return;
            if (distance(l.p, pose) < distance(g.p, pose))
                g.valid = false;
            else
                l.valid = false;
        }
        Pose target = l.valid ? l.p : g.p;
        if (check_motion && l.valid)
            last_scan = m;
        if (l.valid && g.valid) {
            ++dual;
            if (guard) {
                if (innovation_enabled) {
                    // A slowly drifting source can otherwise track its own prediction
                    // and monopolize subsequent updates. Temper the likelihood ratio
                    // and keep both measurements in the estimate.
                    double w = .35;
                    if (started) {
                        if (tick - last_dual > 10)
                            disagreement = 0.;
                        const double cross =
                            (raw_g.y - l.p.y) * std::cos(pose.a) - (raw_g.x - l.p.x) * std::sin(pose.a);
                        disagreement += .035 * (cross - disagreement);
                        last_dual = tick;
                        const double odds =
                            std::clamp(.4 * (innovation(g.p) - innovation(l.p)), -3., 3.);
                        w = std::clamp(1. / (1. + std::exp(odds)), .25, .85);
                    }
                    target = {(1 - w) * l.p.x + w * g.p.x, (1 - w) * l.p.y + w * g.p.y,
                              wrap(l.p.a + w * wrap(g.p.a - l.p.a))};
                } else {
                    target = {.65 * l.p.x + .35 * g.p.x, .65 * l.p.y + .35 * g.p.y,
                              wrap(l.p.a + .35 * wrap(g.p.a - l.p.a))};
                }
            }
        } else
            ++single;
        if (guard && started) {
            double gain = l.valid ? .76 : .55;
            const double dt = .02 * std::clamp(m.stamp - accepted, 1, 5);
            if (innovation_enabled) {
                // Neighbouring fixes share the same sweep residual. Do not treat
                // the 20 Hz correction stream as independent position samples.
                // Filter only the innovation, with a bounded correction at handover.
                gain =
                    std::min(-std::expm1(-dt / .24), .45 * dt / std::max(.01, distance(target, pose)));
            }
            double yaw_gain = gain;
            if (resilient) {
                // Estimate heading drift from the transverse displacement innovation.
                // Angular errors rotate future velocity. Restrict their influence
                // independently of the accepted absolute position update.
                const double cross =
                    (target.y - pose.y) * std::cos(pose.a) - (target.x - pose.x) * std::sin(pose.a);
                const double speed = std::max(0., forward);
                const double yaw_rate = std::clamp(cross * 1.8 / std::max(speed, 5.), -.02, .02);
                double course = dt * yaw_rate * std::clamp((speed - 3.) / 3., 0., 1.);
                yaw_gain = std::min(-std::expm1(-dt / 3.),
                                    .006 * dt / std::max(.001, std::abs(wrap(target.a - pose.a))));
                gain =
                    std::min(-std::expm1(-dt / .19), .55 * dt / std::max(.01, distance(target, pose)));
                pose.a = wrap(pose.a + course);
            }
            pose.x += gain * (target.x - pose.x);
            pose.y += gain * (target.y - pose.y);
            pose.a = wrap(pose.a + yaw_gain * wrap(target.a - pose.a));
        } else
            pose = target;
        accepted = m.stamp;
        started = true;
    }
    void deadline(int tick) {
        if (accepted >= 0) {
            max_age = std::max(max_age, tick - accepted);
            if (tick - accepted > 10)
                ++coast;
        }
        if ((!started && tick >= 15) || (started && tick - accepted >= 16) || !finite(pose))
            stop = true;
        if (stop && first_stop < 0)
            first_stop = tick;
    }
};
} // namespace autoracer::localization
