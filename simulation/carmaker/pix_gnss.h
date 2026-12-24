// Receiver-level simulation only. Position, map station and fault flags stay
// on the simulation side. The filter receives one time-aligned XY fix or none.
#pragma once
#include "gnss_config.h"
#include "pose_filter.hpp"
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <random>

namespace pix {
struct Receiver {
    using Pose = autoracer::localization::Pose;
    using Packet = autoracer::localization::Packet;
    using Fix = autoracer::localization::Fix;
    enum { Fixed, Float, Differential, Single, Propagated, Invalid, Recovering };
    struct Message {
        Packet packet;
        int state = Invalid, arrival = -1;
    };
    Message queue[4]{};
    std::mt19937 engine{receiver_config::seed};
    int cell = 0, state = Fixed, next = 0, ready = 0, last_seen = -1, previous = -1, cursor = 0;
    int stamp = -1, sent = -1, quality = -1;
    bool used = false, anchored = false;
    double east = 0., north = 0.;
    Pose anchor{}, measured{};

    // Track the physical antenna on the frozen course, independently of the
    // estimator and its nearest path index. Search locally to avoid hairpin jumps.
    void locate(Pose p) {
        using namespace receiver_config;
        double best = 1e12;
        const int start = cell;
        for (int k = std::max(0, start - 6); k <= std::min(count - 1, start + 6); ++k) {
            const double dx = p.x - axis[k].x, dy = p.y - axis[k].y;
            const double d = dx * dx + dy * dy;
            if (d < best) {
                cell = k;
                best = d;
            }
        }
        if (!(best < 100.))
            std::abort();
    }
    double normal() {
        const double u = (engine() + .5) / 4294967296.;
        const double w = (engine() + .5) / 4294967296.;
        return std::sqrt(-2. * std::log(u)) * std::cos(6.283185307179586 * w);
    }

    Fix step(int tick, Pose source, double v, double rate,
             const autoracer::localization::Observer &observer, bool screen) {
        using namespace receiver_config;
        if (tick != previous + 1)
            std::abort();
        previous = tick;
        locate(source);
        const int mode = axis[cell].mode;
        if (mode != Fixed)
            ready = tick + 1 + recovery;
        state = mode == Fixed && tick < ready ? Recovering : mode;
        // Internal inertial coasting is initialized from the last simulated
        // solution. A propagated report never borrows a current true position.
        if (anchored) {
            double da = .02 * (rate + .0015);
            anchor.x += .02 * v * 1.003 * std::cos(anchor.a + .5 * da);
            anchor.y += .02 * v * 1.003 * std::sin(anchor.a + .5 * da);
            anchor.a += da;
        }
        sent = stamp = quality = -1;
        measured = {};
        used = false;
        if (tick == next) {
            sent = tick;
            auto timing = cadence[cursor % epochs];
            const double rho = std::exp(-.02 * (tick - last_sample) / correlation_s);
            const double scale = std::sqrt(1. - rho * rho);
            east = rho * east + scale * normal();
            north = rho * north + scale * normal();
            last_sample = tick;
            Pose p{};
            if (state == Propagated)
                p = anchor;
            else if (state != Invalid) {
                p = source;
                p.x += sigma[state] * east - bias[cell] * std::sin(p.a);
                p.y += sigma[state] * north + bias[cell] * std::cos(p.a);
                anchor = p;
                anchored = true;
            }
            const bool emitted = state != Invalid && anchored;
            // Heading isn't a GNSS measurement. Use only the estimated yaw
            // for the odometry rotation from acquisition to delivery.
            p.a = observer.pose.a;
            auto &slot = queue[cursor % 4];
            if (slot.arrival >= tick)
                std::abort();
            slot = {{tick, observer.odo, {p, emitted}, {}}, state, tick + timing.lag};
            next += timing.period;
            ++cursor;
        }
        Message newest{};
        for (auto &msg : queue) {
            if (msg.arrival != tick)
                continue;
            if (msg.packet.stamp > newest.packet.stamp)
                newest = msg;
            msg.arrival = -1;
        }
        if (newest.arrival < 0)
            return {};
        const auto &m = newest.packet;
        stamp = m.stamp;
        quality = newest.state;
        measured = m.gnss.p;
        if (stamp <= last_seen)
            return {};
        last_seen = stamp;
        if (!m.gnss.valid || tick - stamp > max_age || !observer.started ||
            (screen && quality != Fixed))
            return {};
        used = true;
        return {observer.propagate(m, measured), true};
    }
    void trace() const {
        std::printf(" %d %d %d %d %d %d %.8f %.8f\n", cell, state, sent, stamp, quality, int(used),
                    measured.x, measured.y);
    }

  private:
    int last_sample = -10000;
};
} // namespace pix
