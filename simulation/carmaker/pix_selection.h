// Research adaptation of Lee et al. (IAC, arXiv:2207.12232), equations 6-7.
// Replace dual RTK with GNSS XY and scan-matched XY. Both are compared to
// the propagated prior in the same tangent plane. Only NDT supplies heading.
// Synchronized replay only. No use of simulator truth, route or future poses.
#pragma once
#include "pose_filter.hpp"

namespace pix {
using autoracer::localization::Fix;
using autoracer::localization::Pose;
struct Selection : autoracer::localization::Observer {
    // Full planar covariance, row and column order x, y, heading.
    double P[3][3] = {{.01, 0, 0}, {0, .01, 0}, {0, 0, .000625}};
    double lidar_sigma, yaw_sigma, gate;
    // The live controller checks each source even on simultaneous arrivals.
    // Keep the historical filter comparison arms unchanged.
    bool integrity = false, used_fix = false, used_scan = false;
    int fix_fault = 0, scan_fault = 0;
    Pose refinement{};
    bool refined = false;
    Selection(double l, double y, double d) : lidar_sigma(l), yaw_sigma(y), gate(d) {}
    static double sq(double x) { return x * x; }
    void advance(double speed, double rate, const autoracer::localization::Motion &model) {
        const auto previous = pose;
        autoracer::localization::Observer::advance(speed, rate, model);
        // F P F^T with heading sensitivity of the actual odometry increment.
        double u[2] = {previous.y - pose.y, pose.x - previous.x};
        for (int i = 0; i < 2; ++i)
            for (int j = 0; j < 2; ++j)
                P[i][j] += u[i] * P[2][j] + u[j] * P[i][2] + u[i] * u[j] * P[2][2];
        for (int i = 0; i < 2; ++i) {
            P[i][2] += u[i] * P[2][2];
            P[2][i] = P[i][2];
            P[i][i] += sq(.003);
        }
        P[2][2] += sq(.0004);
    }
    double nis(const Pose &z, double variance) const {
        const double x = z.x - pose.x, y = z.y - pose.y, a = P[0][0] + variance, b = P[0][1],
                     d = P[1][1] + variance;
        return (d * x * x - 2 * b * x * y + a * y * y) / (a * d - b * b);
    }
    void correct(int k, double residual, double variance) {
        const double s = P[k][k] + variance;
        const double col[3] = {P[0][k], P[1][k], P[2][k]};
        pose.x += residual * col[0] / s;
        pose.y += residual * col[1] / s;
        pose.a = autoracer::localization::wrap(pose.a + residual * col[2] / s);
        for (int i = 0; i < 3; ++i)
            for (int j = 0; j < 3; ++j)
                P[i][j] -= col[i] * col[j] / s;
    }
    void xy(Pose z, double variance) {
        correct(0, z.x - pose.x, variance);
        correct(1, z.y - pose.y, variance);
    }
    void fuse(int tick, Fix g, Fix l) {
        if (stop)
            return;
        if (g.valid && !finite(g.p)) {
            g.valid = false;
            ++reject;
        }
        if (l.valid && !finite(l.p)) {
            l.valid = false;
            ++reject;
        }
        if (integrity && started && g.valid &&
            (distance(pose, g.p) > .32 ||
             (last_scan.stamp >= 0 && tick - last_scan.stamp <= 10 &&
              distance(propagate(last_scan, last_scan.lidar.p), g.p) > .25))) {
            fix_fault = 1;
            g.valid = false;
            ++reject;
        }
        if (check_motion && l.valid) {
            bool jump = lateral_jump(tick, l.p);
#ifdef PIX_REFINED_ANCHOR
            // Both observations must be consistent with the position that
            // was actually accepted last time. Do not relax the jump bound.
            if (integrity && refined)
                jump = jump || lateral_jump(tick, refinement);
#endif
            if ((integrity || !g.valid) && jump) {
                ++reject;
                scan_fault = 1;
                l.valid = false;
            } else if (integrity && started &&
                       (distance(l.p, pose) > .48 ||
                        std::abs(autoracer::localization::wrap(l.p.a - pose.a)) > .12)) {
                ++reject;
                scan_fault = 2;
                l.valid = false;
            } else if (integrity && refined &&
                       (!finite(refinement) || distance(l.p, refinement) > .38)) {
                ++reject;
                scan_fault = 3;
                l.valid = false;
            } else {
                // Keep the raw scan history for detecting a discontinuity.
                // Never train the next check on a rejected observation.
                last_scan = {tick, odo, g, l};
                if (integrity && refined) {
                    l.p.x = refinement.x;
                    l.p.y = refinement.y;
#ifdef PIX_REFINED_ANCHOR
                    last_scan.lidar.p = l.p;
#endif
                }
            }
        }
        if (!g.valid && !l.valid)
            return;
        if (g.valid && l.valid)
            ++dual;
        else if (g.valid || l.valid)
            ++single;
#ifdef PIX_DIRECT_NDT
        // Keep the same consistency gates and deadline. A successful scan
        // sets the pose directly without a second registration or EKF gain.
        if (l.valid) {
            pose = l.p;
            used_scan = true;
            started = true;
            accepted = tick;
        }
        return;
#endif
        if (!started) {
            if (!l.valid || !finite(l.p))
                return;
            pose = l.p;
            used_scan = true;
            started = true;
            accepted = tick;
            return;
        }
        const double vg = sq(.05), vl = sq(lidar_sigma);
        const double dg = g.valid ? nis(g.p, vg) : INFINITY, dl = l.valid ? nis(l.p, vl) : INFINITY;
        if (gate == 0) { // Ablation: same EKF and motion, no selection.
            used_fix = g.valid;
            used_scan = l.valid;
            if (g.valid)
                xy(g.p, vg);
            if (l.valid)
                xy(l.p, vl);
            if (!g.valid && !l.valid)
                return;
        } else if (dg <= 1. && dl <= 1.) {
            xy(g.p, vg);
        } else if (dg <= gate && dl <= gate) {
            // Complementary weights use scalar distances, not map coordinates.
            const double w = dl / (dg + dl);
            xy({w * g.p.x + (1 - w) * l.p.x, w * g.p.y + (1 - w) * l.p.y, 0.},
               sq(w) * vg + sq(1 - w) * vl);
        } else if (dg <= gate)
            xy(g.p, vg);
        else if (dl <= gate)
            xy(l.p, vl);
        else {
            ++reject;
            return;
        }
        if (l.valid && (!gate || dl <= gate))
            correct(2, autoracer::localization::wrap(l.p.a - pose.a), sq(integrity ? .012 : yaw_sigma));
        accepted = tick;
    }
};
} // namespace pix
