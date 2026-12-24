// CarMaker 15.1. The servo is an identification model, not a calibrated ESC.
// Only the vendor example's vehicle-control callback is replaced. All vehicle
// motion, including the tire forces and yaw response, comes from CarMaker.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <deque>
#include <CarMaker.h>
#include <Car/Vehicle_Car.h>
#include <VehicleControl.h>
#include "autoracer_rc_adapter/rc_vehicle_kinematics.hpp"

struct Control {
    double t, speed, angle;
};

#ifdef HISTORICAL_RC_TRIAL
constexpr double speed_limit = 4.3;
// Commands cannot affect any of the next three samples. In full-course
// tests let the physics engine transmit those samples before waiting for
// the response. Do not shift either actuator's simulation time.
constexpr int ahead = 3;
#else
constexpr double speed_limit = .5;
constexpr int ahead = 0;
#endif
constexpr double period = .05;
constexpr double speed_delay = .17;
constexpr double steering_delay = .24;
static_assert(ahead * period < std::min(speed_delay, steering_delay));

extern "C" int User_VehicleControl_Calc(double dt)
{
    if (SimCore.State != SCState_Simulate) return 0;
    static std::deque<Control> pending;
    static std::deque<double> stamps;
    static int sample = 0;
    static bool ended = false;
    static double speed = 0, angle = 0, requested_angle = 0;
    static double peak = 0, above = 0;
    const double t = SimCore.Time;
    const double v = Car.Fr1.v_0[0]*std::cos(Car.Yaw) + Car.Fr1.v_0[1]*std::sin(Car.Yaw);
    // Do not lose an overshoot between the 20 Hz ROS reports.
    peak = std::max(peak, std::abs(v));
    if (sample > 0 && std::abs(v) > speed_limit) above += dt;
    if (!ended && t + 1e-6 >= sample * period) {
        // The RC feedback channel is a servo angle estimate. The inner/outer
        // tire angles differ under Ackermann steering and cannot be averaged.
        const double steer = angle;
        std::printf("STATE %d %.6f %.8f %.8f %.8f %.8f %.8f %.8f %.12f %.9f\n",
                    sample, t, Car.Fr1.t_0[0], Car.Fr1.t_0[1], Car.Yaw, v, Car.YawRate, steer,
                    peak, above);
        std::fflush(stdout);
        stamps.push_back(t);
        ++sample;
    }
    if (!ended && stamps.size() > ahead) {
        char line[128];
        int seq;
        double u, delta;
        char extra;
        if (!std::fgets(line, sizeof line, stdin) ||
            std::sscanf(line, "%d %lf %lf %c", &seq, &u, &delta, &extra) != 3 ||
            seq != sample - 1 - ahead || !std::isfinite(u) || !std::isfinite(delta) ||
            u < 0 || u > speed_limit || std::abs(delta) > .34900001) {
            ended = true;
            SimStop();
            return 0;
        }
        const auto request = autoracer_rc_adapter::control_to_chassis_motion(
            u, delta, {speed_limit, 0.3, 0.349});
        pending.push_back({stamps.front(), request.speed_mps, request.steering_tire_angle_rad});
        stamps.pop_front();
    }
    // Apply delayed commands without resampling or synthesizing a pose.
    for (const auto &c : pending) {
        if (t - c.t >= speed_delay - 1e-6) speed = c.speed;
    }
    while (!pending.empty() && t - pending.front().t >= steering_delay - 1e-6) {
        requested_angle = pending.front().angle;
        pending.pop_front();
    }
    angle += std::clamp((requested_angle-angle)*(1-std::exp(-dt/.27)), -.85*dt, .85*dt);
    VehicleControl.Gas = 0;
    VehicleControl.Brake = 0;
    VehicleControl.BrakePark = 0;
    VehicleControl.Clutch = 1;
    VehicleControl.GearNo = 0;
    // Rack2StWhl / suspension steer gain from the hash-locked GhostRabbit.
    VehicleControl.Steering.Ang = 16.7 * angle;
    VehicleControl.Steering.AngVel = 16.7 * .85;
    // The .17 s delay is already applied above. Use a separate, provisional
    // 40 ms force response, with the powertrain in neutral.
    constexpr double response = .04;
    double action = (speed-v)/response;
#ifdef RC_STANDSTILL_SERVO_TEST
    // Opt-in actuator comparison only. The original velocity servo has
    // no restoring force at rest. Engage position feedback only after
    // the delayed stop request has brought the car to rest. For a point
    // mass the two gains give a repeated pole at -1/response. Integrate
    // the measured longitudinal velocity, limit the integral term to
    // 1 m/s² and discard it on release. The plant still integrates all
    // motion and reports its full signed velocity, including any rollback.
    static bool driven = false, holding = false;
    static double offset_m = 0.;
    if (speed != 0.) {
        driven = true;
        holding = false;
        offset_m = 0.;
    } else if (driven && std::abs(v) <= .001) {
        holding = true;
    }
    if (holding) {
        const double scale = response*response;
        offset_m = std::clamp(offset_m + dt*v, -scale, scale);
        action = -(2*v/response + offset_m/scale);
    }
#endif
    Car.Virtual.Frc_1[0] = 30.*std::clamp(action, -1., 2.);
    return 0;
}
