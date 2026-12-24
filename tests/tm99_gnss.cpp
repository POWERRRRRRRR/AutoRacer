// Local open-loop probe. The simulator receives body motion; only Replay
// delivers sensor observations to the same estimator as the CarMaker trial.
#include "spec.h"
#if !defined(PIX_TELEMETRY) || !defined(PIX_SELECTION) || !defined(PIX_SPATIAL)
#error "receiver replay requires the frozen spatial estimator with telemetry"
#endif
#include "pix_observer.h"

int main() {
    pix::Replay stream;
    double x, y, yaw, v, rate, command;
    int i;
    while (std::scanf("%d%lf%lf%lf%lf%lf%lf", &i, &x, &y, &yaw, &v, &rate, &command) == 7) {
        if (i < 0 || i >= 21305)
            return 2;
        pix::response.observe(v, rate, command);
        stream.step(scenario, protected_mode, i, {x, y, yaw}, v, rate);
    }
    std::printf("END %d %d\n", stream.tick, stream.observer.first_stop);
    return 0;
}
