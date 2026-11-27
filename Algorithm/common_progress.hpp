#ifndef YLAMP_COMMON_PROGRESS_HPP
#define YLAMP_COMMON_PROGRESS_HPP
#include <algorithm>
#include <array>
#include <cmath>

/* Bounded scalar S-curve + EXACT continuous box average. Pure SI arithmetic,
 * no hardware, heap, cloud, waits or sampled-position differentiation.
 * ponytail: one finite straight-path family, not an arbitrary-path optimizer.
 * Zero-a velocity transitions are independently checked against local Ruckig. */
class CommonProgress {
    struct Phase { double at,q,v,a,j,dt,area; };
    std::array<Phase,264> phases{};
    unsigned count{};
    double clock{},q{},v{},a{},area{},gain{1},width{};
    bool append(double dt,double jerk=0) {
        if (dt<=1e-12) { return true; }
        if (count==phases.size()) { return false; }
        phases[count++]={clock,q,v,a,jerk,dt,area};
        area+=q*dt+v*dt*dt/2+a*dt*dt*dt/6+jerk*dt*dt*dt*dt/24;
        q+=v*dt+a*dt*dt/2+jerk*dt*dt*dt/6;
        v+=a*dt+jerk*dt*dt/2;a+=jerk*dt;clock+=dt;
        return true;
    }
    bool transition(double from,double to,double limit_a,double limit_j) {
        const double dv=std::abs(to-from);
        const double tj=std::min(limit_a/limit_j,std::sqrt(dv/limit_j));
        const double ta=std::max(0.,dv/limit_a-tj);
        const double j=to>from ? limit_j : -limit_j;
        return append(tj,j) && append(ta) && append(tj,-j);
    }
    std::array<double,4> raw(double t,bool integral) const {
        if (t<0) { return {}; }
        if (t>=clock) { return {integral ? area : 0.,0.,0.,0.}; }
        unsigned lo=0,hi=count;
        while (lo+1<hi) {
            const unsigned mid=(lo+hi)/2;
            if (phases[mid].at<=t) { lo=mid; } else { hi=mid; }
        }
        const auto& p=phases[lo];const double h=t-p.at;
        const double x=p.q+p.v*h+p.a*h*h/2+p.j*h*h*h/6;
        const double velocity=p.v+p.a*h+p.j*h*h/2,accel=p.a+p.j*h;
        if (integral) {
            return {p.area+p.q*h+p.v*h*h/2+p.a*h*h*h/6+p.j*h*h*h*h/24,
                    x,velocity,accel};
        }
        return {x,velocity,accel,p.j};
    }
public:
    double duration{},entry_duration{},cruise_velocity{},peak_acceleration{},peak_jerk{};
    bool build(double velocity,double acceleration,double jerk,double half_window,unsigned cycles) {
        if (!std::isfinite(velocity) || !std::isfinite(acceleration) ||
            !std::isfinite(jerk) || !std::isfinite(half_window) ||
            velocity<=0 || acceleration<=0 || jerk<=0 || half_window<=0 ||
            !cycles || cycles>32) { return false; }
        count=0;clock=q=v=a=area=0;gain=1;width=2*half_window;
        const double tj=std::min(acceleration/jerk,std::sqrt(velocity/jerk));
        const double te=2*tj+std::max(0.,velocity/acceleration-tj);
        const double turn_jt=std::min(acceleration/jerk,std::sqrt(2*velocity/jerk));
        const double tr=2*turn_jt+std::max(0.,2*velocity/acceleration-turn_jt);
        /* Integrate half of the symmetric +V -> -V turn for braking space. */
        double x=0,speed=velocity,accel=0,remaining=tr/2;
        const double times[]={turn_jt,tr-2*turn_jt,turn_jt};
        const double jerks[]={-jerk,0.,jerk};
        for (unsigned k=0;k<3 && remaining>1e-12;++k) {
            const double h=std::min(remaining,times[k]);
            x+=speed*h+accel*h*h/2+jerks[k]*h*h*h/6;
            speed+=accel*h+jerks[k]*h*h/2;accel+=jerks[k]*h;remaining-=h;
        }
        const double cruise=(1-2*x)/velocity;
        const double partial=(.5-x-velocity*te/2)/velocity;
        /* A genuine cruise plateau and an entry-only initial-v correction.
         * Reject an infeasible plan, not a motor's instantaneous speed. */
        if (cruise<=width || partial<width) { return false; }
        if (!transition(0,velocity,acceleration,jerk) || !append(partial)) { return false; }
        const double first_turn=clock;
        for (unsigned k=0;k<cycles;++k) {
            if (!transition(velocity,-velocity,acceleration,jerk) || !append(cruise) ||
                !transition(-velocity,velocity,acceleration,jerk) ||
                !append(k+1<cycles ? cruise : partial)) { return false; }
        }
        if (!transition(velocity,0,acceleration,jerk) ||
            std::max({std::abs(q),std::abs(v),std::abs(a)})>1e-8) { return false; }
        duration=clock+width;entry_duration=te+width;
        const double center=first_turn+tr/2+half_window;
        const double peak=sample(center)[0];
        if (!std::isfinite(duration) || duration>120 || peak<=0) { return false; }
        gain=.5/peak;
        cruise_velocity=gain*velocity;
        peak_acceleration=std::abs(sample(center)[2]);
        peak_jerk=gain*jerk; /* Positive average cannot exceed this bound. */
        return std::isfinite(gain);
    }
    std::array<double,4> sample(double t) const {
        if (t<=0 || t>=duration) { return {}; }
        const auto left=raw(t-width,true),right=raw(t,true);
        std::array<double,4> result{};
        for (unsigned i=0;i<4;++i) { result[i]=(right[i]-left[i])*gain/width; }
        return result;
    }
    double entry_acceleration_bound(double velocity,double acceleration,double jerk) const {
        return gain*std::min(acceleration,std::sqrt(velocity*jerk));
    }
};
#endif
