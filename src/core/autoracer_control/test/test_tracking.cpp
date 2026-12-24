#include <autoracer_control/feedback.hpp>
#include <gtest/gtest.h>
#include <filesystem>
#include <iomanip>

namespace {
using namespace autoracer::control;

std::vector<Point> straight() {
    std::vector<Point> path;
    for (int i = 0; i < 128; ++i)
        path.push_back({i * .5, 0., 17., 0., 0., 0.});
    return path;
}

TEST(Feedback, ReferenceAndFrozenTurn) {
    // Golden output from a6d47d9, 50 Hz, radius 120 m. Only the necessary
    // leading samples are retained. No dependency on a track or simulator.
    const auto file = std::filesystem::path(testing::TempDir()) / "autoracer-tracking.csv";
    std::ofstream csv(file);
    ASSERT_TRUE(csv);
    csv << "east_m,north_m,target_mps,grade_dz_ds\n" << std::fixed << std::setprecision(7);
    for (int i = 0; i < 128; ++i) {
        const double a = .5 * i / 120.;
        csv << 120. * sin(a) << ',' << 120. * (1. - cos(a)) << ',' << 14. + sin(a)
            << ',' << .04 * cos(a) << '\n';
    }
    csv.close();
    EXPECT_THROW(read_reference(file.c_str(), 127), std::invalid_argument);
    EXPECT_THROW(read_reference(file.c_str(), 129), std::invalid_argument);
    EXPECT_THROW(read_reference(file.c_str(), 128, true), std::invalid_argument);
    auto path = read_reference(file.c_str(), 128);
    std::filesystem::remove(file);
    FeedbackOptions cfg;
    cfg.response = Coefficients{.0001, .15, .001, .4, -.003};
    cfg.slow = Coefficients{.0002, .17, .001, .4, -.005};
    cfg.nominal_slip = Coefficients{.42, -.006, .3, .004, .002};
    cfg.slow_slip = Coefficients{.17, -.007, .2, .003, .002};
    cfg.tracking.adaptive = cfg.tracking.compensate_lag = true;
    cfg.tracking.speed_limit = 60. / 3.6;
    Feedback driver(path, cfg);
    FeedbackResult y;
    for (int tick = 0; tick <= 97; ++tick) {
        const double t = tick * .02, v = 13. + 2.5 * sin(.32 * t);
        const double a = (13. * t + 2.5 * (1. - cos(.32 * t)) / .32) / 120.;
        const double x = 120. * sin(a), lateral = 120. * (1. - cos(a));
        Observation m;
        m.speed = v;
        m.yaw_rate = v / 120. + .001 * sin(t);
        if (tick % 5 == 0) {
            m.scan_stamp = tick;
            m.scan = {{x, lateral, a}, true};
            m.refinement = {{x + .003, lateral + .004, 0.}, true};
        }
        if (tick % 7 == 0) {
            m.fix_stamp = tick;
            m.satellite = {{x + .001, lateral - .002, 0.}, true};
        }
        ASSERT_EQ(driver.step(tick, m, y), 0);
        ASSERT_TRUE(y.started && !y.stopped);
    }
    EXPECT_EQ(y.index, 53u);
    EXPECT_EQ(y.updated, 95);
    EXPECT_NEAR(y.pose.x, 26.46755119294428, 1e-10);
    EXPECT_NEAR(y.pose.y, 2.9381291204661184, 1e-10);
    EXPECT_NEAR(y.pose.a, .22710826575238333, 1e-10);
    EXPECT_NEAR(y.request.gas, .06122122773371075, 1e-10);
    EXPECT_EQ(y.request.brake, 0.);
    EXPECT_NEAR(y.request.curvature, .008334753236613457, 1e-10);
}

TEST(Feedback, DeadlineUsesAcquisitionTimeAndRemainsLatched) {
    Feedback driver(straight());
    FeedbackResult y;
    Observation m;
    m.scan_stamp = 0;
    m.scan.valid = true;
    ASSERT_EQ(driver.step(0, m, y), 0);
    ASSERT_TRUE(y.used_scan);
    for (int tick = 1; tick <= 19; ++tick) {
        m = {};
        if (tick == 7 || tick == 12) {
            m.scan_stamp = 2;  // duplicate delivery cannot extend support
            m.scan.valid = true;
        }
        if (tick == 19) {
            m.scan_stamp = tick;
            m.scan.valid = true;
        }
        ASSERT_EQ(driver.step(tick, m, y), 0);
        EXPECT_EQ(y.stopped, tick >= 18);
        if (y.stopped) {
            EXPECT_EQ(y.request.gas, 0.);
            EXPECT_GT(y.request.brake, 0.);
        }
    }
}

TEST(Feedback, NoInterleavedStateOrFutureObservations) {
    Feedback slow(straight()), fast(straight());
    FeedbackResult y;
    Observation m;
    m.scan.valid = true;
    m.scan_stamp = 1;
    EXPECT_EQ(fast.step(0, m, y), -4);
    m.scan_stamp = 0;
    m.fix_stamp = 1;
    EXPECT_EQ(fast.step(0, m, y), -2);
    m.fix_stamp = -1;
    ASSERT_EQ(slow.step(0, m, y), 0);
    EXPECT_GT(y.request.gas, 0.);
    m.speed = 15.;
    ASSERT_EQ(fast.step(0, m, y), 0);
    EXPECT_EQ(y.request.gas, 0.);
    EXPECT_GT(y.request.brake, 0.);
    ASSERT_EQ(slow.step(1, {}, y), 0);
    EXPECT_GT(y.request.gas, 0.);
    EXPECT_EQ(y.pose.x, 0.);
    EXPECT_EQ(fast.step(2, m, y), -1);
    FeedbackOptions cfg;
    cfg.max_fix_age = 16;
    EXPECT_THROW(Feedback(straight(), cfg), std::invalid_argument);
}
}  // namespace
