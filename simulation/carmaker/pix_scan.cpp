// One calibrated primary Hesai scan. Caller checks the little-endian PointCloud2 layout.
#include <cmath>
#include <cstdint>
#include <cstring>

struct Point { float x,y,z,intensity; };
struct Pose { double time, p[3], R[9]; };
static_assert(sizeof(Pose)==13*sizeof(double));
static_assert(sizeof(Point)==16);
extern "C" int project_scan(const char *raw,int n,const Pose *poses,int count,
                            double start,Point *out) {
    if (n<=0 || count<2 || !std::isfinite(start)) return -1;
    int j=0,k=0;
    for(int i=0;i<n;i++) {
        Point a;
        double t;
        std::memcpy(&a,raw+26*i,16);
        std::memcpy(&t,raw+26*i+18,8);
        if (!std::isfinite(t) || std::abs(t-start)>.16) return -2;
        if (t<poses[0].time || t>poses[count-1].time) continue;
        double r2=a.x*a.x+a.y*a.y+a.z*a.z;
        if (!(r2>2.5*2.5 && r2<40*40) || !std::isfinite(a.intensity)) continue;
        while (j+2<count && t>poses[j+1].time) ++j;
        while (j>0 && t<poses[j].time) --j;
        const Pose &b=poses[j], &c=poses[j+1];
        if (c.time-b.time>.05) continue;
        double u=(t-b.time)/(c.time-b.time);
        // Interpolate the transformed ray endpoints at INS rate, not the whole scan.
        auto coord=[&](int m) {
            auto apply=[&](const Pose &d) {
                return d.p[m]+d.R[3*m]*a.x+d.R[3*m+1]*a.y+d.R[3*m+2]*a.z;
            };
            double x=apply(b);
            return float(x+u*(apply(c)-x));
        };
        float z=coord(2);
        double dz=z-b.p[2];
        if (dz < -6 || dz>13) continue;
        // Dense near-surface support, decimated far returns for stationary structure.
        if (!(r2<=16*16 && dz<-.35) && i%4!=0) continue;
        out[k++]={coord(0),coord(1),z,a.intensity};
    }
    return k;
}
