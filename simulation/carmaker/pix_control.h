// TM99 controller extracted from pix_driver.cpp. The caller owns a fresh tracker per session.
#pragma once
#include "pix_reference.h"

namespace pix {
// Receding-horizon linear quadratic tracking with v-scheduled slip and
// first-order yaw response. Optimize curvature deviations around feedforward.
// This is a reduced model. Only the applied command is saturated.
static double predict(const std::vector<Point> &path, size_t i, double speed, double cross,
                      double angle, double measured_rate) {
    const double v = std::max(3., speed);
#ifdef PIX_IDENTIFIED
    // Fit only on one nominal training log. No access to the active plant coefficients.
    const double b = pix::response[3] + pix::response[4] * v * v;
    const double gain = 1. / (1. + pix::response[0] * v * v);
    const double tau = (pix::response[1] + pix::response[2] * v) * gain;
#else
    const double b = .34 - .0085 * v * v; // CG slip angle per unit of path curvature
    const double tau = .145 + .005 * v;
    const double gain = 1. / (1. + .00032 * v * v);
#endif
    const int count = std::min(int(path.size() - i - 1), std::max(12, int(2.8 * v)));
    // Value function in homogeneous coordinates [lateral, yaw, yaw_rate/v, 1].
    double P[4][4]{}, command = 0.;
    for (int step = count - 1; step >= 0; --step) {
        const Point &p = path[i + step], &next = path[i + step + 1];
        double ds = std::hypot(next.x - p.x, next.y - p.y);
        double alpha = std::exp(-ds / (v * tau)), m = (1. + alpha) * .5;
        double k = std::remainder(next.angle - p.angle, 2 * M_PI) / ds;
        double A[4][4] = {{1, ds, ds * (b + .5 * ds) * m, -.5 * ds * ds * k},
                          {0, 1, ds * m, -ds * k},
                          {0, 0, alpha, 0},
                          {0, 0, 0, 1}};
        double B[] = {ds * (b + .5 * ds) * (1 - m) * gain, ds * (1 - m) * gain, (1 - alpha) * gain,
                      0};
        // Stage penalties on lateral error, CG course angle and yaw response.
        P[0][0] += 1.;
        P[1][1] += 10.;
        P[1][3] += 10. * b * k;
        P[2][2] += 7.;
        P[2][3] -= 7. * k;
        P[3][1] = P[1][3];
        P[3][2] = P[2][3];
        double PA[4][4]{}, PB[4]{};
        for (int j = 0; j < 4; ++j)
            for (int r = 0; r < 4; ++r) {
                PB[j] += P[j][r] * B[r];
                for (int c = 0; c < 4; ++c)
                    PA[j][c] += P[j][r] * A[r][c];
            }
#ifdef PIX_ADAPTIVE
        // With the actuator lag identified, give the feedback more authority
        // to follow a corner transition on a changing crossfall.
        const double R = 36. + .75 * v * v;
#else
        const double R = 85. + 1.9 * v * v;
#endif
        double den = R, L[] = {0., 0., 0., -R * k / gain};
        for (int j = 0; j < 4; ++j) {
            den += B[j] * PB[j];
            for (int c = 0; c < 4; ++c)
                L[c] += B[j] * PA[j][c];
        }
        if (step == 0)
            command = -(L[0] * cross + L[1] * angle + L[2] * measured_rate / v + L[3]) / den;
        for (int j = 0; j < 4; ++j)
            for (int c = 0; c < 4; ++c) {
                P[j][c] = -L[j] * L[c] / den;
                for (int r = 0; r < 4; ++r)
                    P[j][c] += A[r][j] * PA[r][c];
            }
        P[3][3] = 0.; // The constant has no influence on the optimal input.
    }
    return command;
}

// No simulator symbols or score channel. The only dynamic inputs are the
// estimated planar pose, measured motion and the estimator stop request.
struct Request {
    double gas, brake, curvature;
};
struct Tracker {
    const std::vector<Point> &path;
    bool predictive, learning, error_cap, use_map, long_preview, research;
    const double *steering_map;
    size_t i = 0;
    bool acquired = false, lost = false;
    double speed_limit = 15.; // Original replay and offline controller studies.
    Request step(double x, double y, double yaw, double v, double rate, bool stop, int age = -1) {
        if (lost || !std::isfinite(x) || !std::isfinite(y) || !std::isfinite(yaw) ||
            !std::isfinite(v) || !std::isfinite(rate)) {
            lost = true;
            return {0, 1, 0};
        }
        const auto end = path.size() - 1;
        const auto dist = [&](size_t j) { return std::hypot(path[j].x - x, path[j].y - y); };
        if (!acquired) {
            // Recorded windows can begin in the middle of a route. Seed only
            // from the first live estimate. Reject a conflicting branch.
            double best = 5.;
            for (size_t j = 0; j < end; ++j) {
                if (std::cos(yaw - path[j].angle) < .7)
                    continue;
                const double d = dist(j);
                if (d < best) {
                    best = d;
                    i = j;
                    acquired = true;
                }
            }
            if (!acquired) {
                lost = true;
                return {0, 1, 0};
            }
        }
        const auto limit = std::min(end, i + 6);
        while (i < limit && dist(i + 1) < dist(i))
            ++i;
        if (dist(i) > 5. || v < -1. || v > 20.) {
            lost = true;
            return {0, 1, 0};
        }
        if (i >= end - 1) {
            return {0, .7, 0};
        }
        double look = std::clamp(1.9 + .36 * v, 2.2, 8.);
        // Evaluate a longer preview at speed without changing the tight-turn gain.
        if (long_preview)
            look += .45 * std::max(0., v - 7.);
        size_t j = i;
        while (j < end && dist(j) < look)
            ++j;
        double dx = path[j].x - x, dy = path[j].y - y;
        double lat = dy * std::cos(yaw) - dx * std::sin(yaw);
        double k = 2 * lat / std::max(3., dx * dx + dy * dy);
        const auto &p = path[i];
        const double ey = std::cos(p.angle) * (y - p.y) - std::sin(p.angle) * (x - p.x);
        const double along = std::cos(p.angle) * (x - p.x) + std::sin(p.angle) * (y - p.y);
        const auto &next = path[i + 1];
        double slope =
            std::remainder(next.angle - p.angle, 2 * M_PI) / std::hypot(next.y - p.y, next.x - p.x);
        double epsi = std::remainder(yaw - p.angle - along * slope, 2 * M_PI);
        if (predictive && v > 2.) {
            double weight = std::clamp((v - 2.) / 2., 0., 1.);
            double cross = ey, angle = epsi;
#if defined(PIX_ADAPTIVE) && defined(PIX_SPEED_LIMIT_MPS)
            if (research && age >= 0 && v > 6.) {
                // Add yaw lead for the slower steering response. Fit the response
                // from past commands and gyro only. Fade in over 6–8 m/s.
                const double blend = std::min(1., (v - 6.) / 2.);
                const double ay = std::clamp(slope * v * v, -5., 5.);
                angle -= .00135 * blend * pix::response.weight * ay;
                cross *= 1. + .35 * blend;
            }
#endif
            k += weight * (predict(path, i, v, cross, angle, rate) - k);
        }
        if (use_map) {
            // L1 guidance plus a steady-state inverse steering map, trained offline.
            double a = std::clamp((v - 5.) / 2.5, 0., 4.);
            double c = std::clamp(std::abs(k) * v * v / 2., 0., 3.);
            int row = std::min(3, int(a)), col = std::min(2, int(c));
            auto lookup = [&](int r) {
                const double *cell = steering_map + 4 * r + col;
                return cell[0] + (cell[1] - cell[0]) * (c - col);
            };
            k *= lookup(row) + (lookup(row + 1) - lookup(row)) * (a - row);
        }
        if (learning)
            k += p.correction;
        size_t n = std::min(end, i + std::max(1, int(std::round(v * .34))));
        double target = path[n].speed;
        if (stop) {
            const double braking = std::clamp(.75 - .045 * std::abs(v * rate), .48, .75);
            return {0, braking, std::clamp(k, -.32, .32)};
        }
        if (age >= 0) {
            double excess = std::max((std::abs(ey) - .28) / .34, (std::abs(epsi) - .09) / .08);
            target = std::min(target, speed_limit * (1. - .66 * std::clamp(excess, 0., 1.)));
            if (age > 10)
                target = std::min(target, 7.);
        }
        if (error_cap) {
            // THICV controller_manager, simple_controller_pix2 launch thresholds.
            double exceed = std::max(std::abs(ey) / .6, std::abs(epsi) / .30) - 1.;
            double cap = std::max(10. / 3.6, speed_limit * (1. - std::max(0., exceed)));
            target = std::min(target, cap);
        }
        double ff = (path[n].speed * path[n].speed - path[n - 1].speed * path[n - 1].speed) /
                    (2 * std::hypot(path[n].x - path[n - 1].x, path[n].y - path[n - 1].y));
        if (age >= 0 && target < path[n].speed)
            ff = std::min(ff, 0.);
        // A sampled braking ramp must not hold a stationary vehicle upstream
        // of a nonzero crawl target. The stop controller still has priority.
        if (research && v < target && v < 1.)
            ff = std::max(0., ff);
        double accel = 1.9 * (target - v) + ff + 9.81 * path[i].grade + .13 + .0007 * v * v;
        if (age >= 0 && research) {
            // Use measured speed, grade and deceleration reserve. The
            // independent scorer still measures the plant peak at every step.
            const double resistance = .13 + .0007 * v * v;
            const double slope_force = 9.81 * path[i].grade + resistance;
            const double horizontal_limit = speed_limit / std::hypot(1., path[i].grade);
            const double governor = 3.1 * (horizontal_limit - .35 - v) + slope_force;
            accel = std::min(governor, 2.35 * (target - v) + ff + slope_force);
            if (accel < 0.)
                accel *= 1.22;
        }
        if (i >= end - 6)
            accel = 1.7 * (std::min(2., dist(end)) - v) + 9.81 * path[i].grade + .13;
        return {std::clamp(accel / 4.4, 0., .442), std::clamp(-accel / 9., 0., .85),
                std::clamp(k, -.32, .32)};
    }
};
} // namespace pix
