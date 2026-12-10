#ifndef YLAMP_FIVE_CSV_HPP
#define YLAMP_FIVE_CSV_HPP
#include "five_trajectory.h"
#include "five_workspace.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <ruckig/ruckig.hpp>

/* PC-optimized finite quintic curve + single-target reset/hold lifecycle.
 * No raw CSV, optimization, lookahead or replanning in the PLAY path.
 * Coefficients are expanded and continuously bounded BEFORE execution.
 * q/v/a share one polynomial; quantized C3 seams must agree within .02 rad/s^3.
 * points is borrowed from the owning, noncopyable FiveTrajectory_State. */
class FiveCSV {
    static constexpr double rad=.01745329251994329577;
    static constexpr double seam_tolerance=.02; /* Float32 knot encoding only. */
    static constexpr unsigned choose[6][6]={{1},{1,1},{1,2,1},{1,3,3,1},
        {1,4,6,4,1},{1,5,10,10,5,1}};
    // Keep Ruckig's tiny-set sort out of the caller's GCC 16 bounds analysis.
    [[gnu::noinline]] static const double* first_root(ruckig::roots::PositiveSet<double,3>& roots) {
        return roots.begin();
    }
    struct Segment {
        double c[5][5]{};
        std::array<double,3> sample(unsigned i,double t,double h) const {
            const auto& a=c[i];const double u=t/h;
            return {u*(a[0]+u*(a[1]+u*(a[2]+u*(a[3]+u*a[4])))),
                    (a[0]+u*(2*a[1]+u*(3*a[2]+u*(4*a[3]+5*u*a[4]))))/h,
                    (2*a[1]+u*(6*a[2]+u*(12*a[3]+20*u*a[4])))/(h*h)};
        }
        double jerk(unsigned i,double u,double h) const {
            const auto& a=c[i];return (6*a[2]+u*(24*a[3]+60*u*a[4]))/(h*h*h);
        }
        std::array<double,2> bounds(unsigned axis,unsigned derivative,double h) const {
            double power[6]={0,c[axis][0],c[axis][1],c[axis][2],c[axis][3],c[axis][4]};
            unsigned n=5;
            for (unsigned d=0;d<derivative;++d,--n) {
                for (unsigned i=0;i<n;++i) { power[i]=(i+1)*power[i+1]/h; }
            }
            std::array<double,2> result{INFINITY,-INFINITY};
            /* Positive Bernstein hull after eight subdivisions: a continuous
             * enclosure, not a sampled-extrema test. Same contract on PC. */
            for (unsigned k=0;k<8;++k) {
                double restricted[6]{};
                double offset_power[6]={1},scale_power[6]={1};
                for (unsigned i=1;i<=n;++i) {
                    offset_power[i]=offset_power[i-1]*(k*.125);
                    scale_power[i]=scale_power[i-1]*.125;
                }
                for (unsigned i=0;i<=n;++i) {
                    for (unsigned j=i;j<=n;++j) {
                        restricted[i]+=power[j]*choose[j][i]*offset_power[j-i]*scale_power[i];
                    }
                }
                for (unsigned i=0;i<=n;++i) {
                    double b=0;
                    for (unsigned j=0;j<=i;++j) { b+=restricted[j]*choose[i][j]/choose[n][j]; }
                    result[0]=std::min(result[0],b);result[1]=std::max(result[1],b);
                }
            }
            return result;
        }
    };
    std::array<Segment,FIVE_TRAJECTORY_CAPACITY-1> segments{};
    ruckig::Ruckig<5> planner{.002};
    ruckig::InputParameter<5> input;
    ruckig::Trajectory<5> reset;
    const FiveTrajectory_Point *points{};
    double lower[5]{},upper[5]{},play_peak[5]{},anchor[5]{},source_first[5]{};
    unsigned count{};
    uint32_t reset_ms{},body_ms{},action_ms{},hold_at{};
    uint8_t stage{FIVE_CSV_RESET};
    bool confirmed{};
    /* Private completion observer. Never replace measured control feedback.
     * Position extrema cover the entire candidate hold, not just its ends. */
    double stable_lo[5]{},stable_hi[5]{},speed_magnitude[5]{};
    uint32_t feedback_at{};
    bool filter_ready{};

    void hold(FiveMIT_Reference& r) const {
        for (unsigned i=0;i<5;++i) {
            r.position_deg[i]=anchor[i];r.velocity_rad_s[i]=r.acceleration_rad_s2[i]=0;
        }
    }
    void body(uint32_t ms,FiveMIT_Reference& r) const {
        const uint32_t time=std::min(ms,body_ms);
        unsigned index=0,hi=count;
        while (index+1<hi) {
            const unsigned mid=(index+hi)/2;
            if (time>=points[mid].at_ms-points[0].at_ms) { index=mid; } else { hi=mid; }
        }
        const auto& s=segments[index];
        const double h=(points[index+1].at_ms-points[index].at_ms)*.001;
        const double t=(time-(points[index].at_ms-points[0].at_ms))*.001;
        for (unsigned i=0;i<5;++i) {
            const auto value=s.sample(i,std::clamp(t,0.,h),h);
            r.position_deg[i]=anchor[i]+(points[index].position_deg[i]-source_first[i])+value[0]/rad;
            r.velocity_rad_s[i]=ms>=body_ms ? 0.f:static_cast<float>(value[1]);
            r.acceleration_rad_s2[i]=ms>=body_ms ? 0.f:static_cast<float>(value[2]);
        }
    }
public:
    bool append(const FiveTrajectory_Point& first,const FiveTrajectory_Point& a,
                const FiveTrajectory_Point& b,unsigned index) {
        if (index>=segments.size() || b.at_ms<=a.at_ms) { return false; }
        Segment next{};
        const double h=(b.at_ms-a.at_ms)*.001;
        double next_lower[5],next_upper[5],next_peak[5];
        for (unsigned i=0;i<5;++i) {
            const double d=(b.position_deg[i]-double(a.position_deg[i]))*rad;
            const double v=a.velocity_rad_s[i]*h,w=b.velocity_rad_s[i]*h;
            const double aa=a.acceleration_rad_s2[i]*h*h,bb=b.acceleration_rad_s2[i]*h*h;
            auto& c=next.c[i];
            c[0]=v;c[1]=aa/2;c[2]=10*d-6*v-4*w-1.5*aa+.5*bb;
            c[3]=-15*d+8*v+7*w+1.5*aa-bb;c[4]=6*d-3*v-3*w-.5*aa+.5*bb;
            for (double value:c) { if (!std::isfinite(value)) { return false; } }
            double peak=std::max(std::abs(a.velocity_rad_s[i]),std::abs(b.velocity_rad_s[i]));
            auto roots=ruckig::roots::solve_cubic(20*c[4],12*c[3],6*c[2],2*c[1]);
            for (auto root=first_root(roots);root!=roots.end();++root) {
                const double u=*root;
                if (u>0 && u<1) { peak=std::max(peak,std::abs(next.sample(i,u*h,h)[1])); }
            }
            next_peak[i]=std::max(index ? play_peak[i] : 0.,peak);
            const auto& limit=g_five_trajectory_limits[i];
            const double limits[]={limit.velocity_rad_s,limit.acceleration_rad_s2,limit.jerk_rad_s3};
            for (unsigned derivative=1;derivative<=3;++derivative) {
                const auto range=next.bounds(i,derivative,h);
                if (std::max(std::abs(range[0]),std::abs(range[1]))>limits[derivative-1]) { return false; }
            }
            const double before=index ? segments[index-1].jerk(i,1,
                (a.at_ms-(&first)[index-1].at_ms)*.001) : 0;
            if (std::abs(next.jerk(i,0,h)-before)>seam_tolerance) { return false; }
            const auto range=next.bounds(i,0,h);
            const double offset=a.position_deg[i]-first.position_deg[i];
            next_lower[i]=std::min(index ? lower[i] : 0.,offset+range[0]/rad);
            next_upper[i]=std::max(index ? upper[i] : 0.,offset+range[1]/rad);
        }
        std::copy_n(next_lower,5,lower);std::copy_n(next_upper,5,upper);
        std::copy_n(next_peak,5,play_peak);
        points=&first;segments[index]=next;count=index+1;body_ms=b.at_ms-first.at_ms;
        return true;
    }
    bool play_speed_allowed(double floor) const {
        // PLAY is one C3 curve; its knot witnesses subdivide the same ramps.
        for (double peak:play_peak) { if (peak>0 && peak<floor) { return false; } }
        return true;
    }
    bool prepare(const FiveTrajectory_Point& first,const FiveMIT_State& x) {
        const auto& config=g_five_trajectory_csv_reset;
        if (!count || !body_ms || !config.hold_ms ||
            !std::isfinite(config.velocity_filter_s) || config.velocity_filter_s<=0 ||
            !std::isfinite(config.stability_span_deg) || config.stability_span_deg<=0) { return false; }
        for (unsigned i=0;i<5;++i) { source_first[i]=first.position_deg[i]; }
        /* Whole-envelope work is accumulated per uploaded point, not a
         * 512-span burst on the owner thread just before RESET starts. */
        const double last_h=(points[count].at_ms-points[count-1].at_ms)*.001;
        for (unsigned i=0;i<5;++i) {
            if (std::abs(segments[count-1].jerk(i,1,last_h))>seam_tolerance) { return false; }
        }
        if (!FiveWorkspace_Place(x.software_deg,lower,upper,anchor)) { return false; }
        input.control_interface=ruckig::ControlInterface::Position;
        input.synchronization=ruckig::Synchronization::None;
        input.duration_discretization=ruckig::DurationDiscretization::Continuous;
        for (unsigned i=0;i<5;++i) {
            const auto& limit=g_five_trajectory_limits[i];
            input.current_position[i]=x.software_deg[i]*rad;
            input.current_velocity[i]=x.velocity_rad_s[i];input.current_acceleration[i]=0;
            input.target_position[i]=anchor[i]*rad;
            input.target_velocity[i]=input.target_acceleration[i]=0;
            input.max_velocity[i]=std::min(limit.velocity_rad_s,g_five_trajectory_csv_reset.velocity_rad_s);
            input.max_acceleration[i]=limit.acceleration_rad_s2;input.max_jerk[i]=limit.jerk_rad_s3;
        }
        if (!input.validate<false>(false,true) ||
            planner.calculate(input,reset)!=ruckig::Result::Working) { return false; }
        const double milliseconds=std::ceil(reset.get_duration()*500)*2;
        if (!std::isfinite(milliseconds) || milliseconds>120000-body_ms ||
            milliseconds+body_ms+g_five_trajectory_csv_reset.hold_ms>120000) { return false; }
        reset_ms=std::max<uint32_t>(2U,static_cast<uint32_t>(milliseconds));
        std::array<ruckig::Bound,5> bounds;reset.get_position_extrema(bounds);
        double lo[5],hi[5];
        for (unsigned i=0;i<5;++i) { lo[i]=bounds[i].min/rad;hi[i]=bounds[i].max/rad; }
        if (!FiveWorkspace_TrajectoryBounds(x.software_deg,anchor,lo,hi)) { return false; }
        action_ms=reset_ms+g_five_trajectory_csv_reset.hold_ms;
        stage=FIVE_CSV_RESET;confirmed=false;hold_at=0;filter_ready=false;feedback_at=0;
        return true;
    }
    uint32_t duration() const { return action_ms+body_ms; }
    void status(FiveTrajectory_Status& out,const FiveTrajectory_Point *points) const {
        out.stage=stage;out.timing_confirmed=confirmed;
        out.duration_ms=duration();
        for (unsigned k=0;k<=count && k<FIVE_TRAJECTORY_RUCKIG_CAPACITY;++k) {
            out.knot_ms[k]=action_ms+points[k].at_ms-points[0].at_ms;
        }
    }
    uint32_t knot(unsigned index) const { return action_ms+points[index].at_ms-points[0].at_ms; }
    void sample(uint32_t elapsed,FiveMIT_Reference& r) const {
        if (elapsed<reset_ms) {
            std::array<double,5> q,v,a;reset.at_time(elapsed*.001,q,v,a);
            for (unsigned i=0;i<5;++i) {
                r.position_deg[i]=q[i]/rad;r.velocity_rad_s[i]=static_cast<float>(v[i]);
                r.acceleration_rad_s2[i]=static_cast<float>(a[i]);
            }
        } else if (elapsed<action_ms) { hold(r); }
        else { body(elapsed-action_ms,r); }
    }
    bool tick(uint32_t elapsed,const FiveMIT_State& x,FiveMIT_Reference& r,bool& finished) {
        finished=false;
        if (elapsed<reset_ms) { sample(elapsed,r);return true; }
        if (!confirmed) {
            for (unsigned i=0;i<5;++i) {
                if (!std::isfinite(x.software_deg[i]) || !std::isfinite(x.velocity_rad_s[i])) { return false; }
            }
            if (filter_ready && elapsed<feedback_at) { return false; }
            const auto& config=g_five_trajectory_csv_reset;
            const double dt=filter_ready ? (elapsed-feedback_at)*.001 : 0;
            const double alpha=dt/(config.velocity_filter_s+dt);
            bool stopped=true;
            for (unsigned i=0;i<5;++i) {
                const double speed=std::abs(x.velocity_rad_s[i]);
                /* Seed from the real measurement, never a fictitious zero. */
                speed_magnitude[i]=filter_ready ?
                    speed_magnitude[i]+alpha*(speed-speed_magnitude[i]) : speed;
                stopped &= std::abs(x.software_deg[i]-anchor[i])<=config.position_tolerance_deg &&
                    speed_magnitude[i]<=config.velocity_tolerance_rad_s;
                if (stage==FIVE_CSV_HOLD) {
                    stable_lo[i]=std::min(stable_lo[i],x.software_deg[i]);
                    stable_hi[i]=std::max(stable_hi[i],x.software_deg[i]);
                    stopped &= stable_hi[i]-stable_lo[i]<=config.stability_span_deg;
                }
            }
            filter_ready=true;feedback_at=elapsed;
            if (!stopped) { stage=FIVE_CSV_SETTLE;hold(r);return true; }
            if (stage!=FIVE_CSV_HOLD) {
                stage=FIVE_CSV_HOLD;hold_at=elapsed;
                std::copy_n(x.software_deg,5,stable_lo);std::copy_n(x.software_deg,5,stable_hi);
            }
            if (elapsed-hold_at<config.hold_ms) { hold(r);return true; }
            action_ms=elapsed;confirmed=true;stage=FIVE_CSV_PLAY;
        }
        body(elapsed-action_ms,r);
        finished=elapsed-action_ms>=body_ms;
        if (finished) { stage=FIVE_CSV_DONE; }
        return true;
    }
};
#endif
