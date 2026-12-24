// CarMaker 15.1 simulation only. No CAN or ROS outputs.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <vector>
#include <Road.h>
#include <CarMaker.h>
#include <Car/Vehicle_Car.h>
#include <Car/PowerFlow.h>
#include <Car/Susp.h>
#include <VehicleControl.h>
#include "spec.h"
#include "pix_reference.h"
#ifdef PIX_REPLAY
#include "pix_observer.h"
#endif

namespace {
// Separate model sensitivity only. Fit a tangent plane to the original
// surface over a tire footprint. No force, friction or onRoad overrides.
struct Footprint {
    tRoadEval *road{};
    int wheel;
    size_t index{};
    long calls{};
    double dz{}, slope{};
};
void *contact_init(tInfos *, const char *, int wheel, int, int) {
    return new Footprint{nullptr,wheel};
}
int contact_plane(void *ctx, void *arg, void *, double) {
    auto &p = *static_cast<Footprint *>(ctx);
    auto &cp = *static_cast<tTireCPModIF *>(arg);
    if (!p.road) p.road = RoadNewRoadEval(Env.Road,ROAD_BUMP_ALL,ROAD_OT_MIN|ROAD_OT_NUV,"PIXPlane");
    if (!p.road) return -1;
    // Uncalibrated static half-chord sqrt(2 R Fz/Kz - (Fz/Kz)^2).
    constexpr double compression = 1200./150000.;
    const double r = std::sqrt(2*radius*compression-compression*compression);
    double z=0., gx=0., gy=0.;
    for (int i=-1;i<=1;++i) for (int j=-1;j<=1;++j) {
        tRoadGeoIn in{{cp.CP_0[0]+i*r,cp.CP_0[1]+j*r,cp.CP_0[2]}};
        tRoadGeoOut out{};
        if (RoadGeoEval(p.road,"PIXPlane",&in,&out)!=ROAD_Ok ||
            std::abs(out.xyz[2]-cp.CP_0[2])>.5) return -1;
        z+=out.xyz[2]; gx+=i*out.xyz[2]; gy+=j*out.xyz[2];
    }
    gx/=6*r; gy/=6*r; z/=9.;
    const double n=std::sqrt(1.+gx*gx+gy*gy);
    p.dz=std::max(p.dz,std::abs(z-cp.CP_0[2]));
    p.slope=std::max(p.slope,std::hypot(gx,gy));
    ++p.calls;
    cp.CP_0[2]=z;
    cp.Nev_0[0]=-gx/n; cp.Nev_0[1]=-gy/n; cp.Nev_0[2]=1./n;
    return 0;
}
// Diagnostic sensitivity: interpolate through the original XYZ samples with
// continuous transverse sections. The contact surface differs from native IPG.
// No changes to the centerline, widths, friction, dynamics, or scoring.
struct Section { double x,y,z,tx,ty; };
static std::vector<Section> sections() {
    std::vector<Section> road;
    FILE *f=std::fopen("sections","r");
    if(!f) std::abort();
    Section p{};
    while(std::fscanf(f,"%lf%lf%lf",&p.x,&p.y,&p.z)==3) road.push_back(p);
    std::fclose(f);
    if(road.size()!=42663) std::abort();
    // Gaussian-weight tangent estimates over about half a wheelbase (sigma).
    // Vertices and their elevations stay fixed. No corner-specific overrides.
    for(int i=0;i<int(road.size());++i) {
        double dx=0., dy=0.;
        for(int j=std::max(0,i-12);j<std::min(int(road.size())-1,i+12);++j) {
            const double d=(j+.5-i)*.25/(wheelbase*.5);
            double w=std::exp(-.5*d*d);
            dx+=w*(road[j+1].x-road[j].x); dy+=w*(road[j+1].y-road[j].y);
        }
        road[i].tx=dx/std::hypot(dx,dy); road[i].ty=dy/std::hypot(dx,dy);
    }
    return road;
}
int contact_section(void *ctx, void *arg, void *, double) {
    static const auto road=sections();
    auto &p=*static_cast<Footprint *>(ctx);
    auto &cp=*static_cast<tTireCPModIF *>(arg);
    auto station=[&](const Section &r) {
        return r.tx*(cp.CP_0[0]-r.x)+r.ty*(cp.CP_0[1]-r.y);
    };
    size_t &i=p.index;
    while(i>0 && station(road[i])<0.) --i;
    while(i+2<road.size() && station(road[i+1])>=0.) ++i;
    const auto &a=road[i], &b=road[i+1];
    const double s=station(a), t=station(b);
    if (s-t<=.01) std::abort();
    const double u=s/(s-t), z=a.z+(b.z-a.z)*u;
    double gx=(b.z-a.z)*((1.-u)*a.tx+u*b.tx)/(s-t);
    double gy=(b.z-a.z)*((1.-u)*a.ty+u*b.ty)/(s-t);
    const double n=std::sqrt(1.+gx*gx+gy*gy);
    p.dz=std::max(p.dz,std::abs(z-cp.CP_0[2]));
    if(!std::isfinite(z) || p.dz>.5) std::abort();
    p.slope=std::max(p.slope,std::hypot(gx,gy));
    ++p.calls;
    cp.CP_0[2]=z;
    cp.Nev_0[0]=-gx/n; cp.Nev_0[1]=-gy/n; cp.Nev_0[2]=1./n;
    return 0;
}
void contact_end(void *ctx, const char *) {
    auto *p=static_cast<Footprint *>(ctx);
    std::printf("FOOTPRINT %d %ld %.7f %.7f\n",p->wheel,p->calls,p->dz,p->slope);
    if (p->road) RoadDeleteRoadEval(p->road);
    delete p;
}
double drive, braking, front, rear, torque[4];
struct Motors { double inertia[4], boost[4]; };
void *motors(tInfos *inf, void *arg, const char *key, const char *) {
    auto *c = static_cast<tPowerTrainCfgIF *>(arg);
    int ver = 0;
    const auto *kind = SimCore_GetKindInfo(inf, ModelClass_PowerTrain, key, 0, 1, &ver);
    if (!kind || PowerTrain_GetCfgOutIF(inf, c, kind) || c->nWheels != 4 ||
        c->PTKind != PTKind_BEV || c->GBKind != GBKind_NoGearBox) return nullptr;
    auto *m = new Motors{};
    std::copy_n(c->Wheel_Iyy, 4, m->inertia);
    return m;
}
int initial(void *, void *setup, void *data) {
    auto &p = *static_cast<tPowerTrainIF *>(data);
    for (int i=0; i<4; ++i)
        p.WheelOut[i].rotv = static_cast<tPowerTrainPreSimIF *>(setup)->Whl_rotv[i];
    return 0;
}
int hub(void *ctx, void *data, void *, double dt) {
    auto &p = *static_cast<tPowerTrainIF *>(data);
    const bool running = SimCore.State == SCState_Simulate;
    p.OperationState = running ? OperState_Driving : PowerTrain_TargetOperationState();
    p.SelectorCtrl_Out = p.SelectorCtrl_In;
    // Continuous torque/power envelope. A brief peak is reserved for acceleration.
    auto &motors = *static_cast<Motors *>(ctx);
    for (int i=0; i<4; ++i) {
        auto &w = p.WheelOut[i];
        double omega = std::max(1., std::abs(w.rotv));
        const double demand = running ? drive * peak_nm : 0.;
        const double continuous = std::min(rated_nm, rated_w / omega);
        // A hub can exceed rated power well below rated torque. Only cool the
        // reserve after demand drops, never while the limiter is binding.
        double &used = motors.boost[i];
        used = std::clamp(used + (demand > continuous ? dt : -dt*.25), 0., 3.);
        const double limit = used >= 3. ? continuous : std::min(peak_nm, peak_w/omega);
        torque[i] = w.Trq_Drive = std::min(demand, limit);
        w.Trq_Supp2WC = -w.Trq_Drive;
    }
    double inertia[4]{}, contact[4]{};
    PT_Wheels_UpdateTrq(dt, static_cast<Motors *>(ctx)->inertia, inertia, contact);
    for (int i=0; i<4; ++i) {
        auto &w = p.WheelOut[i];
        if (running || SimCore.State == SCState_EndIdleGet)
            w.rotv += dt*(contact[i]+torque[i])/inertia[i];
        if (SimCore.State == SCState_EndIdleSet) w.rotv = 0.;
        w.rot += dt*w.rotv;
    }
    return 0;
}

void *steer_init(tInfos *inf, void *arg, const char *key, const char *) {
    int ver = 0;
    if (!SimCore_GetKindInfo(inf, ModelClass_Steering, key, 0, 1, &ver)) return nullptr;
    auto *c = static_cast<tSteeringCfgIF *>(arg);
    c->SInputKind = c->PrefByDriver = SIK_Angle;
    return c;
}
void rack(tSteeringIFLR &rod, double target, double dt) {
    const double q = target/6.;
    const double rate = dt>0 ? (q-rod.q)/dt : 0.;
    rod.qpp = dt>0 ? (rate-rod.qp)/dt : 0.;
    rod.qp = rate;
    rod.q = q;
    rod.iSteer2q = .01;
}
int steer(void *, void *arg, void *, double dt) {
    auto &u = *static_cast<tSteeringIF *>(arg);
    const double k = (std::tan(front)-std::tan(rear))/wheelbase;
    auto ack = [k](double axle, double y) {
        const double limit = (y*k > 0. ? 30. : 27.)*M_PI/180.;
        return std::clamp(std::atan2(std::tan(axle), 1.-y*k), -limit, limit);
    };
    rack(u.L, ack(front, track/2), dt);
    rack(u.R, ack(front, -track/2), dt);
    // The second rear Linear2D input is opposite wheel travel, not steer.
    // Supply only rear knuckle rotation through the external kinematics API.
    for (int i : {2,3}) {
        double rad = ack(rear, i == 2 ? track/2 : -track/2);
        auto &angle = Susp_Ext.Kin_tExt[i][ixrz];
        Susp_Ext.Kin_vExt[i][ixrz] = dt>0 ? (rad-angle)/dt : 0.;
        angle = rad;
    }
    return 0;
}
}  // namespace

extern "C" int User_Register() {
    tModelClassDescr plane{};
    plane.VersionId = 1;
    plane.New_InfDir3Int = contact_init;
    plane.Calc = contact_plane;
    plane.Delete = contact_end;
    if (Model_Register(ModelClass_TireCPMod, "PIXPlane", &plane)) return -1;
    plane.Calc = contact_section;
    if (Model_Register(ModelClass_TireCPMod, "PIXSection", &plane)) return -1;
    tModelClassDescr motor{}, axle{};
    motor.VersionId = axle.VersionId = 1;
    motor.New = motors;
    motor.PreSimSetup = initial;
    motor.Calc = hub;
    motor.Delete = [](void *p, const char *) { delete static_cast<Motors *>(p); };
    axle.New = steer_init;
    axle.Calc = steer;
    axle.Delete = [](void *, const char *) {};
    if (Model_Register(ModelClass_PowerTrain, "PIXHub", &motor)) return -1;
    return Model_Register(ModelClass_Steering, "PIX4WS", &axle);
}

struct Request { double gas, brake, curvature; };
#ifdef PIX_SENSOR_LOOP
// Only the plant runs here. Every command must acknowledge the current sample.
// stdin is the private simulation pipe. Never synthesize a fallback command.
static Request exchange(double t, double x, double y, double yaw, double v) {
    static int seq=0;
    std::printf("FRAME %d %.6f %.9f %.9f %.9f %.9f %.9f %.9f %.9f %.9f",
                seq,t,x,y,Car.Fr1.t_0[2],Car.Roll,Car.Pitch,yaw,v,Car.YawRate);
    for(int k=0;k<4;k++) std::printf(" %.9f",Car.Tire[k].WheelSpd);
    for(int k=0;k<4;k++) std::printf(" %.9f",Car.Susp[k].SteerAngle);
    std::printf("\n");
    std::fflush(stdout);
    char line[180], extra;
    int ack, done;
    Request u{};
    if (!std::fgets(line,sizeof(line),stdin) ||
        std::sscanf(line,"ACT %d %lf %lf %lf %d %c",&ack,&u.gas,&u.brake,&u.curvature,&done,&extra)!=5 ||
        ack!=seq || !(u.gas>=0 && u.gas<=.442 && u.brake>=0 && u.brake<=1 && std::abs(u.curvature)<=.32) ||
        u.gas*u.brake!=0 || (done!=0 && done!=1) || (done && (u.gas>0 || u.brake<=0)))
        std::abort();
    ++seq;
    if(done)SimStop();
    return u;
}
#else
static Request control(double t, double x, double y, double yaw, double v);
#endif
extern "C" int User_VehicleControl_Calc(double dt) {
    if (SimCore.State != SCState_Simulate) return 0;
    static double next = 0.;
    static Request request{};
    const double t = SimCore.Time, yaw = Car.Yaw;
    const double x = Car.Fr1.t_0[0]+origin*std::cos(yaw);
    const double y = Car.Fr1.t_0[1]+origin*std::sin(yaw);
    const double v = Car.Fr1.v_0[0]*std::cos(yaw)+Car.Fr1.v_0[1]*std::sin(yaw);
    static double peak = 0.;
    static double unloaded = 0., loss = 0., longest = 0.;
#ifdef PIX_SENSOR_LOOP
    // The sensor driver estimates horizontal longitudinal speed. The separate
    // speed limit includes lateral and downhill velocity at every solver step.
    const auto &velocity = Car.Fr1.v_0;
    const double magnitude = std::sqrt(velocity[0]*velocity[0] + velocity[1]*velocity[1]
                                       + velocity[2]*velocity[2]);
    if (!std::isfinite(magnitude)) std::abort();
    peak = std::max(peak, magnitude);
#else
    peak = std::max(peak, std::abs(v));
#endif
    double load = 1e6;
    static double height[4]{}, max_step[4]{};
    for (int i=0;i<4;++i) {
        const auto &w=Car.Tire[i];
        load=std::min(load,w.Frc_W[2]);
        double step=std::abs(w.P_0[2]-height[i]);
        if (t>0 && step>.003 && step>max_step[i]) {
            max_step[i]=step;
            std::printf("HEIGHT t=%.3f i=%d x=%.6f y=%.6f before=%.6f after=%.6f v=%.4f\n",
                        t,i,w.P_0[0],w.P_0[1],height[i],w.P_0[2],v);
        }
        height[i]=w.P_0[2];
    }
    if (load <= 1.) {
        unloaded += dt;
        if (loss == 0.) {
            for (int i=0; i<4; ++i) {
                const auto &wheel=Car.Tire[i];
                std::printf("CONTACT t=%.3f wheel=%d zRoad=%.5f zWheel=%.5f Fz=%.2f\n",
                             t,i,wheel.P_0[2],wheel.C_0[2],wheel.Frc_W[2]);
            }
        }
    }
    loss = load <= 1. ? loss + dt : 0.;
    longest = std::max(longest,loss);
    if (t >= next-1e-7) {
        next += .02;
#ifdef PIX_ADAPTIVE
        pix::response.observe(v,Car.YawRate,request.curvature);
#endif
#ifdef PIX_SENSOR_LOOP
        request = exchange(t,x,y,yaw,v);
#else
        request = control(t,x,y,yaw,v);
#endif
        std::printf("S %.4f %.6f %.6f %.6f %.7f %.6f %.6f %.6f %.6f %.6f %.6f",
                    t,x,y,Car.Fr1.t_0[2],yaw,v,Car.YawRate,request.gas,request.brake,request.curvature,braking);
        for (double nm: torque) std::printf(" %.5f",nm);
        for (int i=0;i<4;++i) std::printf(" %.7f",Car.Susp[i].SteerAngle);
        for (int i=0;i<4;++i) std::printf(" %.2f",Car.Tire[i].Frc_W[2]);
        std::printf(" %.17g %.5f %.5f\n",peak,unloaded,longest);
    }
    auto lag = [dt](double &state, double target, double tau) {
        state += (target-state)*(-std::expm1(-dt/tau));
    };
    lag(drive, request.gas, drive_tau);
    lag(braking, request.brake, brake_tau);
    lag(front, std::atan(wheelbase*(1-rear_share)*request.curvature), front_tau);
    lag(rear, -std::atan(wheelbase*rear_share*request.curvature), front_tau);
    VehicleControl.Gas = drive;
    VehicleControl.Brake = braking;
    VehicleControl.BrakePark = 0.;
    VehicleControl.GearNo = 0;
    VehicleControl.Clutch = 0.;
    VehicleControl.Steering.Ang = front*15.;
    return 0;
}

#ifndef PIX_SENSOR_LOOP
using pix::Point;

// Receding-horizon linear quadratic tracking with v-scheduled slip and
// first-order yaw response. Optimize curvature deviations around feedforward.
// This is a reduced model. Only the applied command is saturated.
static double predict(const std::vector<Point> &path, size_t i, double speed,
                      double cross, double angle, double measured_rate) {
    const double v=std::max(3.,speed);
#ifdef PIX_IDENTIFIED
    // Fit only on one nominal training log. No access to the active plant coefficients.
    const double b=pix::response[3]+pix::response[4]*v*v;
    const double gain=1./(1.+pix::response[0]*v*v);
    const double tau=(pix::response[1]+pix::response[2]*v)*gain;
#else
    const double b=.34-.0085*v*v; // CG slip angle per unit of path curvature
    const double tau=.145+.005*v;
    const double gain=1./(1.+.00032*v*v);
#endif
    const int count=std::min(int(path.size()-i-1), std::max(12,int(2.8*v)));
    // Value function in homogeneous coordinates [lateral, yaw, yaw_rate/v, 1].
    double P[4][4]{}, command=0.;
    for (int step=count-1;step>=0;--step) {
        const Point &p=path[i+step], &next=path[i+step+1];
        double ds=std::hypot(next.x-p.x,next.y-p.y);
        double alpha=std::exp(-ds/(v*tau)), m=(1.+alpha)*.5;
        double k=std::remainder(next.angle-p.angle,2*M_PI)/ds;
        double A[4][4]={{1,ds,ds*(b+.5*ds)*m,-.5*ds*ds*k},
                        {0,1,ds*m,-ds*k},{0,0,alpha,0},{0,0,0,1}};
        double B[]={ds*(b+.5*ds)*(1-m)*gain,ds*(1-m)*gain,(1-alpha)*gain,0};
        // Stage penalties on lateral error, CG course angle and yaw response.
        P[0][0]+=1.; P[1][1]+=10.; P[1][3]+=10.*b*k;
        P[2][2]+=7.; P[2][3]-=7.*k;
        P[3][1]=P[1][3]; P[3][2]=P[2][3];
        double PA[4][4]{}, PB[4]{};
        for(int j=0;j<4;++j) for(int r=0;r<4;++r) {
            PB[j]+=P[j][r]*B[r];
            for(int c=0;c<4;++c) PA[j][c]+=P[j][r]*A[r][c];
        }
#ifdef PIX_ADAPTIVE
        // With the actuator lag identified, give the feedback more authority
        // to follow a corner transition on a changing crossfall.
        const double R=36.+.75*v*v;
#else
        const double R=85.+1.9*v*v;
#endif
        double den=R, L[]={0.,0.,0.,-R*k/gain};
        for(int j=0;j<4;++j) {
            den+=B[j]*PB[j];
            for(int c=0;c<4;++c) L[c]+=B[j]*PA[j][c];
        }
        if(step==0) command=-(L[0]*cross+L[1]*angle+L[2]*measured_rate/v+L[3])/den;
        for(int j=0;j<4;++j) for(int c=0;c<4;++c) {
            P[j][c]=-L[j]*L[c]/den;
            for(int r=0;r<4;++r) P[j][c]+=A[r][j]*PA[r][c];
        }
        P[3][3]=0.; // The constant has no influence on the optimal input.
    }
    return command;
}

// The diagnostic replay replaces the pose before projection and feedback.
static Request control(double t, double x, double y, double yaw, double v) {
    static const auto path = bench_only ? std::vector<Point>{} : pix::load(learning);
    if (path.empty()) {
        if (t>16.) SimStop();
        return {t>1. && t<8. ? .442 : 0., t>=9. ? .45 : 0., t>6. && t<8. ? .035 : 0.};
    }
    if (observation_stress) {
        // Bounded time-varying lateral drift and heading bias. Ground truth
        // remains unchanged for the independent scorer.
        double bias=.12*std::sin(.47*t)+.04*std::sin(1.73*t);
        x-=bias*std::sin(yaw); y+=bias*std::cos(yaw);
        yaw+=.012*std::sin(.87*t);
    }
    static size_t i = 0;
    static double stopped = 0;
#ifdef PIX_REPLAY
    static pix::Replay stream;
    stream.step(scenario,protected_mode,i,{x,y,yaw},v,Car.YawRate);
    const auto &o=stream.observer;
    if (!o.started) {
        if (o.stop) SimStop();
        return {0,.55,0};
    }
    x=o.pose.x;
    y=o.pose.y;
    yaw=o.pose.a;
#endif
    const auto end = path.size()-1;
    const auto dist = [&](size_t j) { return std::hypot(path[j].x-x, path[j].y-y); };
    const auto limit = std::min(end,i+6);
    while (i<limit && dist(i+1)<dist(i)) ++i;
    if (dist(i)>5. || v < -1. || v > 20.) {
        SimStop();
        return {0,1,0};
    }
    if (i>=end-1) {
        stopped = std::abs(v)<.05 ? stopped+.02 : 0.;
        if (stopped>2.) SimStop();
        return {0,.7,0};
    }
    double look = std::clamp(1.9+.36*v,2.2,8.);
    // Evaluate a longer preview at speed without changing the tight-turn gain.
    if (long_preview) look += .45*std::max(0.,v-7.);
    size_t j = i;
    while (j<end && dist(j)<look) ++j;
    double dx = path[j].x-x, dy = path[j].y-y;
    double lat = dy*std::cos(yaw)-dx*std::sin(yaw);
    double k = 2*lat/std::max(3.,dx*dx+dy*dy);
    const auto &p=path[i];
    const double ey=std::cos(p.angle)*(y-p.y)-std::sin(p.angle)*(x-p.x);
    const double along=std::cos(p.angle)*(x-p.x)+std::sin(p.angle)*(y-p.y);
    const auto &next=path[i+1];
    double slope=std::remainder(next.angle-p.angle,2*M_PI)/std::hypot(next.y-p.y,next.x-p.x);
    double epsi=std::remainder(yaw-p.angle-along*slope,2*M_PI);
    if (predictive && v>2.) {
        double weight=std::clamp((v-2.)/2.,0.,1.);
        k+=weight*(predict(path,i,v,ey,epsi,Car.YawRate)-k);
    }
    if (use_map) {
        // L1 guidance plus a steady-state inverse steering map, trained offline.
        double a=std::clamp((v-5.)/2.5,0.,4.);
        double c=std::clamp(std::abs(k)*v*v/2.,0.,3.);
        int row=std::min(3,int(a)),col=std::min(2,int(c));
        auto lookup=[&](int r) {
            const double *cell=steering_map+4*r+col;
            return cell[0]+(cell[1]-cell[0])*(c-col);
        };
        k*=lookup(row)+(lookup(row+1)-lookup(row))*(a-row);
    }
    if (learning) k+=p.correction;
    size_t n = std::min(end,i+std::max(1,int(std::round(v*.34))));
    double target = path[n].speed;
#ifdef PIX_REPLAY
    if (o.stop) {
        stopped=std::abs(v)<.05 ? stopped+.02 : 0.;
        if (stopped>1.3) SimStop();
        // Reserve grip for following a bend while shedding speed. The .75
        // straight-line demand is a simulation hypothesis, not a brake map.
        double lateral=std::abs(v*Car.YawRate);
        double braking=std::clamp(.75-.045*lateral,.48,.75);
        return {0,braking,std::clamp(k,-.32,.32)};
    }
    if (protected_mode) {
        const double excess=std::max((std::abs(ey)-.28)/.34,(std::abs(epsi)-.09)/.08);
        const double limit=15.*(1.-.66*std::clamp(excess,0.,1.));
        target=std::min(target,limit);
        if (stream.tick-1-o.accepted>10) target=std::min(target,7.);
    }
#endif
    if (error_cap) {
        // THICV controller_manager, simple_controller_pix2 launch thresholds.
        double exceed=std::max(std::abs(ey)/.6,std::abs(epsi)/.30)-1.;
        double cap=std::max(10./3.6,15.*(1.-std::max(0.,exceed)));
        target=std::min(target,cap);
    }
    double ff = (path[n].speed*path[n].speed-path[n-1].speed*path[n-1].speed) /
                (2*std::hypot(path[n].x-path[n-1].x,path[n].y-path[n-1].y));
    // A sampled braking ramp must not hold a stationary vehicle upstream
    // of a nonzero crawl target. The stop controller still has priority.
    if (research && v < target && v < 1.) ff = std::max(0.,ff);
#ifdef PIX_REPLAY
    if (target<path[n].speed) ff=std::min(ff,0.);
#endif
    double accel = 1.9*(target-v) + ff + 9.81*path[i].grade + .13 + .0007*v*v;
    if (i >= end-6) accel = 1.7*(std::min(2.,dist(end))-v)+9.81*path[i].grade+.13;
    return {std::clamp(accel/4.4,0.,.442), std::clamp(-accel/9.,0.,.85),
            std::clamp(k,-.32,.32)};
}
#endif
