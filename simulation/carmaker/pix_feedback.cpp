// One instance per isolated run. No plant state, residual table or score file.
#include "feedback.h"
#include "pix_observer.h"

#include "pix_control.h"

namespace {
struct Drive {
    pix::Observer filter;
    std::vector<pix::Point> route;
    const double table[20]{};
    pix::Tracker tracker;
    double command = 0.;
    double stop_boost = -1.;
    int last = -1, next = 0;
    int last_scan = -1, support = -1;
    pix::Packet history[16]{};
#ifdef PIX_LIDAR_ONLY
    pix::Pose increment{};
#endif
    explicit Drive(const char *path)
        : route(pix::load(false, path)),
          tracker{route, true, false, false, false, true, true, table} {
#ifdef PIX_SPEED_LIMIT_MPS
        tracker.speed_limit = PIX_SPEED_LIMIT_MPS;
#endif
    }
};
} // namespace
extern "C" Drive *create(const char *path) {
    pix::response = pix::Response{};
    return new Drive(path);
}
extern "C" void dispose(Drive *d) { delete d; }
extern "C" const double *manual_seed() {
#ifdef PIX_MANUAL_SEED
    static constexpr double point[] = {PIX_MANUAL_SEED};
    static_assert(sizeof(point) == 4 * sizeof(double));
    return point;
#else
    return nullptr;
#endif
}
extern "C" int calibrate() {
#ifdef PIX_FIXED_RADIUS
    return 0;
#else
    return 1;
#endif
}
extern "C" int ndt_mode() {
#ifdef PIX_LIDAR_ONLY
    return 2;
#elif defined(PIX_DIRECT_NDT)
    return 1;
#else
    return 0;
#endif
}
extern "C" int feedback_v3(Drive *d, int tick, int scan_stamp, const double *in, double *out) {
    auto &o = d->filter;
    if (manual_seed() && in[2] != -1)
        return -7;
    o.integrity = true;
    o.used_fix = o.used_scan = false;
    o.scan_fault = o.fix_fault = 0;
    if (ndt_mode() && (in[10] != 0 || (tick >= 3 && in[2] != -1)))
        return -6;
    o.refined = in[10] == 1;
    o.refinement = {in[11], in[12], 0};
    const double v = in[0], rate = in[1];
    if (tick != d->next++ || !std::isfinite(v) || !std::isfinite(rate))
        return -1;
    pix::response.observe(v, rate, d->command);
#ifdef PIX_LIDAR_ONLY
    // Control still sees wheel speed and gyro. Localization propagates only
    // the last two accepted LiDAR poses in world coordinates.
    const auto previous = o.last_scan;
    o.pose.x += d->increment.x;
    o.pose.y += d->increment.y;
    o.pose.a = autoracer::localization::wrap(o.pose.a + d->increment.a);
    o.odo = o.pose;
#else
    if (tick)
        o.advance(v, rate);
#endif
    d->history[tick % 16] = {tick, o.odo, {o.pose, false}, {}};
    pix::Fix gnss{}, lidar{};
    const int stamp = int(in[2]);
    if (stamp > tick || stamp < -1)
        return -2;
    if (stamp > d->last) {
        d->last = stamp;
        if (o.started && in[3] == 0 && tick - stamp <= max_fix_age) {
            auto &h = d->history[stamp % 16];
            if (h.stamp == stamp) {
                gnss = {o.propagate(h, {in[4], in[5], h.gnss.p.a}), true};
            }
        }
    }
    if (scan_stamp > tick || scan_stamp < -1 || (in[6] == 1) != (scan_stamp >= 0))
        return -4;
    if (scan_stamp > d->last_scan) {
        d->last_scan = scan_stamp;
        if (tick - scan_stamp <= max_fix_age) {
            const auto &past = d->history[scan_stamp % 16];
            if (past.stamp != scan_stamp)
                return -5;
            lidar = {{in[7], in[8], in[9]}, true};
            if (scan_stamp != tick) {
                lidar.p = o.propagate(past, lidar.p);
                if (o.refined)
                    o.refinement = o.propagate(past, {in[11], in[12], in[9]});
            }
        }
    }
    if (lidar.valid || gnss.valid)
        o.update(tick, {tick, o.odo, gnss, lidar}, true);
#ifdef PIX_LIDAR_ONLY
    if (o.used_scan) {
        if (previous.stamp >= 0) {
            const double dt = tick - previous.stamp;
            d->increment = {(o.pose.x - previous.lidar.p.x) / dt,
                            (o.pose.y - previous.lidar.p.y) / dt,
                            autoracer::localization::wrap(o.pose.a - previous.lidar.p.a) / dt};
        }
        o.last_scan.odo = o.odo = o.pose;
    }
#endif
    // A late packet must not buy a fresh 320 ms at its delivery time.
    if (o.used_fix)
        d->support = std::max(d->support, stamp);
    if (o.used_scan)
        d->support = std::max(d->support, scan_stamp);
    const int updated = o.accepted;
    o.accepted = d->support;
    // Before arming, brake while the stationary receiver acquires a fix.
    // A moving vehicle or a previously armed vehicle never gets this grace.
    if (o.started || tick >= 100 || std::abs(v) >= .2)
        o.deadline(tick);
    o.accepted = updated;
    pix::Request u{0, .55, 0};
    if (o.started)
        u = d->tracker.step(o.pose.x, o.pose.y, o.pose.a, v, rate, o.stop, tick - d->support);
    if (o.stop && std::isfinite(v) && std::isfinite(rate)) {
        // Size the emergency request once. Wheel speed falls under braking
        // and must not erase the original stopping-distance requirement.
        // Allow 320 ms detection and 200 ms pressure lag. The 2.8 m/s²
        // baseline and 4.8 m/s² per unit pressure are simulation estimates.
        if (d->stop_boost < 0.) {
            const double remaining = std::max(1., 40. - .52 * std::abs(v));
            const double required = v * v / (2. * remaining);
            d->stop_boost = std::clamp((required - 2.8) / 4.8, 0., .30);
        }
        const double reserve = std::clamp((4.5 - std::abs(v * rate)) / 2.5, 0., 1.);
        u.brake = std::min(1., u.brake + d->stop_boost * reserve);
    }
    if (d->tracker.lost || o.stop)
        u = {0, std::max(.55, u.brake), u.curvature};
    d->command = u.curvature;
    double values[] = {o.pose.x,
                       o.pose.y,
                       o.pose.a,
                       double(o.started),
                       double(o.stop || d->tracker.lost),
                       double(d->tracker.i),
                       u.gas,
                       u.brake,
                       u.curvature,
                       double(o.accepted),
                       double(gnss.valid),
                       gnss.p.x,
                       gnss.p.y,
                       double(o.dual),
                       double(o.reject),
                       double(o.used_fix), double(o.used_scan),
                       double(o.fix_fault), double(o.scan_fault)};
    for (int j = 0; j < 19; j++) {
        if (!std::isfinite(values[j]))
            return -3;
        out[j] = values[j];
    }
    return 0;
}
