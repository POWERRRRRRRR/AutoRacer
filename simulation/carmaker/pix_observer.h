// Diagnostic observation stream for CarMaker. No vehicle I/O.
// Position errors are measured offline against registration priors. The absolute
// measurements themselves and outages are synthesized by the test harness.
#pragma once
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <vector>

#include "pose_filter.hpp"
#ifdef PIX_RECEIVER
#include "pix_gnss.h"
#endif
#ifdef PIX_SELECTION
#include "pix_selection.h"
#endif

namespace pix {
using autoracer::localization::Fix;
using autoracer::localization::Motion;
using autoracer::localization::Packet;
using autoracer::localization::Pose;
using autoracer::localization::shift;
struct Response : Motion {
    Response() {
#ifdef PIX_IDENTIFIED
        response_model = ::response_model;
#endif
#ifdef PIX_ADAPTIVE
        slow_model = ::slow_model;
#endif
#ifdef PIX_SLIP
        nominal_slip = ::nominal_slip;
        slow_slip = ::slow_slip;
#endif
    }
};
inline Response response;
#ifdef PIX_SELECTION
struct Observer : Selection {
    Observer() : Selection(selection[0], selection[1], selection[2]) {
#ifdef PIX_CONSISTENCY
        check_motion = true;
#endif
    }
    void advance(double v, double rate) { Selection::advance(v, rate, response); }
    void update(int tick, const Packet &m, bool guard) {
        if (!guard || tick != m.stamp || last >= tick) {
            ++late;
            return;
        }
        last = tick;
        fuse(tick, m.gnss, m.lidar);
    }
};
#else
struct Observer : autoracer::localization::Observer {
    Observer() {
#ifdef PIX_CONSISTENCY
        check_motion = true;
#endif
#ifndef PIX_INNOVATION
        innovation_enabled = false;
#endif
#ifndef PIX_RESILIENT
        resilient = false;
#endif
    }
    void advance(double v, double rate) {
        autoracer::localization::Observer::advance(v, rate, response);
    }
};
#endif
struct Record {
    int index;
    double clear[5], haze[5]; // accepted, support, lateral, longitudinal, yaw
};
inline std::vector<Record> read_records() {
    FILE *file = std::fopen("observations", "r");
    if (!file)
        std::abort();
    std::vector<Record> rows;
    Record r{};
    while (std::fscanf(file, "%d", &r.index) == 1) {
        if (r.index < 0 || r.index >= 21305 || (!rows.empty() && r.index < rows.back().index))
            std::abort();
        for (double *a : {r.clear, r.haze}) {
            for (int i = 0; i < 5; i++)
                if (std::fscanf(file, "%lf", a + i) != 1 || !std::isfinite(a[i]))
                    std::abort();
            if ((a[0] != 0 && a[0] != 1) || a[1] < 0 || a[1] > 1)
                std::abort();
        }
        rows.push_back(r);
    }
    if (!std::feof(file) || rows.empty())
        std::abort();
    std::fclose(file);
    return rows;
}
inline const Record &adjacent(const std::vector<Record> &rows, int i) {
    auto it = std::lower_bound(rows.begin(), rows.end(), i,
                               [](const Record &r, int n) { return r.index < n; });
    if (it == rows.end() || (it != rows.begin() && i - (it - 1)->index < it->index - i))
        --it;
    return *it;
}

struct Replay {
    Observer observer;
#ifdef PIX_RECEIVER
    Receiver receiver;
#else
    Packet history[32]{};
#endif
    int tick = 0, lost = 0, degraded = 0, jumps = 0, delays = 0;
    void step(int mode, bool guard, int i, Pose source, double v, double rate) {
        static const auto rows = read_records();
        double t = .02 * tick;
        if (tick) {
#ifdef PIX_SPATIAL
            // Independent simulated odometry imperfections in both paired arms.
            observer.advance(v * 1.001, rate + .00045 + .00035 * std::sin(.37 * t));
#else
            observer.advance(v, rate);
#endif
        }
#ifdef PIX_RECEIVER
        if (mode != 2 || !guard) std::abort();
        const auto &r = adjacent(rows, i);
        auto a = r.clear;
        Fix lidar{shift(source, a[2], a[3], a[4]),
                  a[0] == 1 && a[1] >= .60 && std::abs(r.index - i) <= 32};
        if (tick % 5 != 0 && tick % 5 != 2)
            lidar = {};
        auto gnss = receiver.step(tick, source, v, rate, observer, PIX_RECEIVER == 2);
        const bool tunnel = receiver.state == Receiver::Propagated || receiver.state == Receiver::Invalid;
        lost += tunnel;
        if (lidar.valid || gnss.valid)
            observer.update(tick, {tick, observer.odo, gnss, lidar}, guard);
#else
        // Scenario clock, never used to inform the filter of the true fault.
        bool multi = mode == 6;
        double phase = std::fmod(t, 113.);
        bool tunnel = (mode == 2 || multi) && phase >= 31. && phase < 39.;
#ifdef PIX_SPATIAL
        // Pin loss to map cross-sections, independently of speed and elapsed time.
        tunnel = (mode == 2 || multi) && i % 2400 >= 1200 && i % 2400 < 1560;
#endif
        bool haze = (mode == 3 || multi) && phase >= 63. && phase < 80.;
        bool jump =
            (mode == 5 || multi) && ((phase > 12. && phase < 13.) || (phase > 88. && phase < 89.));
        bool slow = (mode == 4 || multi) && phase >= 41. && phase < 61.;
        bool blackout = mode == 7 && t >= 52.;
        bool expired = mode == 8 && t >= 52.;
        const auto &r = adjacent(rows, i);
        auto a = haze ? r.haze : r.clear;
        Fix lidar{shift(source, a[2], a[3], a[4]),
                  a[0] == 1 && a[1] >= .60 && std::abs(r.index - i) <= 32};
        if (jump && lidar.valid) {
            lidar.p = shift(lidar.p, .78, .12, .075);
            ++jumps;
        }
        Fix gnss{
            shift(source, .026 * std::sin(.83 * t), .033 * std::sin(.29 * t), .002 * std::sin(.47 * t)),
            !tunnel};
        if (mode == 5 && t < .6) {
            gnss.p = shift(gnss.p, .25, 0., .02);
        }
#ifdef PIX_BIAS_TEST
        // Sub-threshold GNSS multipath on top of the ordinary scenario.
        if (phase >= 20. && phase < 30.)
            gnss.p = shift(gnss.p, .21 * std::sin(.3141592653589793 * (phase - 20.)), 0., .009);
#endif
#ifdef PIX_TELEMETRY
        // Same position-only receiver contract as the vehicle. Propagating
        // the predicted yaw adds no direct GNSS heading observation.
        gnss.p.a = observer.started ? observer.pose.a : lidar.p.a;
        if (!observer.started && !lidar.valid)
            gnss.valid = false;
#endif
        if (blackout) {
#ifdef PIX_DISPLACED
            gnss.valid = false;
            if (lidar.valid) {
                lidar.p = shift(lidar.p, displaced, 0., 0.);
                ++jumps;
            }
#else
            gnss.valid = lidar.valid = false;
#endif
        }
        if (tunnel || blackout)
            ++lost;
        if (haze)
            ++degraded;
        history[tick % 32] = {tick, observer.odo, gnss, lidar};
        // Nominal 20 Hz. During compute stalls, 10 Hz with a 100 ms delivery delay.
        if (slow || expired)
            ++delays;
        if ((slow ? tick % 5 == 0 : (tick % 5 == 0 || tick % 5 == 2))) {
            int delay = expired ? 24 : (slow ? 5 : 0);
            if (tick >= delay)
                observer.update(tick, history[(tick - delay) % 32], guard);
        }
#endif
        observer.deadline(tick);
#ifdef PIX_TELEMETRY
        const auto &estimate = observer.pose;
        std::printf("EST %d %.7f %.7f %.8f %d %d", tick, estimate.x, estimate.y, estimate.a,
                    int(tunnel), i);
#ifdef PIX_RECEIVER
        receiver.trace();
#else
        std::printf("\n");
#endif
#endif
        if (tick % 50 == 0 || observer.first_stop == tick) {
            const auto &o = observer;
#ifdef PIX_ADAPTIVE
            std::printf("RESP %d %.8f\n", tick, response.weight);
#endif
            std::printf("OBS %d %d %d %d %d %d %d %d %d %d %d %d %d\n", tick, o.dual, o.single, o.late,
                        o.reject, o.coast, o.max_age, o.first_stop, lost, degraded, jumps, delays,
                        int(o.stop));
        }
        ++tick;
    }
};
} // namespace pix
