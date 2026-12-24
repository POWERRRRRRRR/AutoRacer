// Diagnostic adapter. Input carries observations and motion only, never reference poses.
#include "spec.h"

#include "pix_observer.h"
#include "pix_selection.h"
#include <cstring>
#if !defined(PIX_ADAPTIVE) || !defined(PIX_INNOVATION)
#error "missing filter calibration"
#endif

int main(int argc, char **argv) {
    const bool integrity = argc == 2 && !std::strcmp(argv[1], "--integrity");
#if !defined(PIX_SELECTION) || !defined(PIX_CONSISTENCY)
    if (integrity)
        return 2;
#endif
    if (argc != 1 && argc != 4 && !integrity)
        return 2;
    const bool kalman = argc == 4;
    pix::Selection initial(kalman ? std::atof(argv[1]) : .1, kalman ? std::atof(argv[2]) : .02,
                           kalman ? std::atof(argv[3]) : 0.);
    auto selected = initial;
    pix::Observer o;
    auto &active = kalman ? static_cast<autoracer::localization::Observer &>(selected)
                          : static_cast<autoracer::localization::Observer &>(o);
    double v, rate, nx, ny, yaw, gx, gy, command;
    int tick, gnss, ndt;
    while (std::scanf("%d%lf%lf%lf%lf%lf%lf%lf%d%d%lf", &tick, &v, &rate, &nx, &ny, &yaw, &gx, &gy,
                      &gnss, &ndt, &command) == 11) {
        if (!tick) {
            pix::response = {};
            o = {};
            selected = initial;
        }
#if defined(PIX_SELECTION) && defined(PIX_CONSISTENCY)
        if (integrity) {
            int valid;
            double x, y;
            if (std::scanf("%d%lf%lf", &valid, &x, &y) != 3 || valid < 0 || valid > ndt ||
                !std::isfinite(x) || !std::isfinite(y))
                return 3;
            o.integrity = true;
            o.refined = valid;
            o.refinement = {x, y, 0.};
        }
#endif
        pix::response.observe(v, rate, command);
        if (tick) {
            if (kalman)
                selected.advance(v, rate, pix::response);
            else
                o.advance(v, rate);
        }
        if (gnss || ndt) {
            // The receiver supplies no heading. Suppress angular correction
            // from GNSS by retaining the predicted heading.
            pix::Fix g{{gx, gy, active.started ? active.pose.a : yaw}, gnss && (active.started || ndt)};
            pix::Fix l{{nx, ny, yaw}, bool(ndt)};
            if (kalman)
                selected.fuse(tick, g, l);
            else
                o.update(tick, {tick, o.odo, g, l}, true);
        }
        active.deadline(tick);
        std::printf("%.8f %.8f %.9f %d\n", active.pose.x, active.pose.y, active.pose.a,
                    int(active.stop));
    }
    return std::feof(stdin) ? 0 : 1;
}
