// Offline command sink. One causal sequence per reset, no command publisher.
#include "pix_control.h"

int main(int argc, char **argv) {
    if (argc != 7)
        return 2;
    double table[20];
    for (auto &v : table)
        if (std::scanf("%lf", &v) != 1 || !std::isfinite(v) || v < .8 || v > 1.2)
            return 3;
    const auto flag = [&](int n) { return std::atoi(argv[n]) == 1; };
    auto path = pix::load(flag(2));
    pix::Tracker track{path, flag(1), flag(2), flag(3), flag(4), flag(5), flag(6), table};
    int tick, stop;
    double x, y, yaw, v, rate;
    int next = 0;
    while (std::scanf("%d%lf%lf%lf%lf%lf%d", &tick, &x, &y, &yaw, &v, &rate, &stop) == 7) {
        if (tick != next)
            return 4;
        if (!tick) {
            track.i = 0;
            track.lost = false;
            track.acquired = false;
        }
        next = (next + 1) % 1100;
        const auto q = track.step(x, y, yaw, v, rate, stop);
        std::printf("%.8f %.8f %.8f %d\n", q.gas, q.brake, q.curvature, int(track.lost));
    }
    return next == 0 && std::feof(stdin) ? 0 : 5;
}
