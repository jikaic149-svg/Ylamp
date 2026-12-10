#include "five_trajectory.h"
#include "five_workspace.h"
#include "motor_config.h"
#include "../Algorithm/common_progress.hpp"
#include "five_csv.hpp"
#include <array>
#include <cmath>
#include <cstring>
#include <new>
#include <ruckig/ruckig.hpp>

namespace {
constexpr double rad=.01745329251994329577;
constexpr unsigned all_components=(1U<<15)-1U;
using Profile=ruckig::Trajectory<5>;
struct LegacyEngine {
    ruckig::Ruckig<5> planner{.002};
    ruckig::InputParameter<5> input;
    std::array<Profile,FIVE_TRAJECTORY_RUCKIG_CAPACITY> segments;
};
struct CruiseEngine { CommonProgress curve; };
union Engine {
    LegacyEngine legacy;
    CruiseEngine cruise;
    FiveCSV csv;
    Engine() {} ~Engine() {}
};
static_assert(sizeof(Engine)<=sizeof(FiveTrajectory_State::engine));
static_assert(sizeof(FiveTrajectory_State)<=160*1024,"bounded AXI trajectory state");
static_assert(alignof(Engine)<=alignof(FiveTrajectory_State));
Engine& engine(FiveTrajectory_State *s)
{
    return *std::launder(reinterpret_cast<Engine *>(s->engine.bytes));
}
const Engine& engine(const FiveTrajectory_State *s)
{
    return *std::launder(reinterpret_cast<const Engine *>(s->engine.bytes));
}
uint32_t hash_word(uint32_t hash,uint32_t word)
{
    for (unsigned i=0;i<4;++i) { hash=(hash^((word>>(8*i))&255U))*16777619U; }
    return hash;
}
uint32_t point_hash(uint32_t hash,const FiveTrajectory_Point& point)
{
    hash=hash_word(hash,point.at_ms);
    for (unsigned d=0;d<3;++d) {
        const float *values=d==0 ? point.position_deg :
            d==1 ? point.velocity_rad_s : point.acceleration_rad_s2;
        for (unsigned i=0;i<5;++i) {
            uint32_t bits;std::memcpy(&bits,&values[i],4);hash=hash_word(hash,bits);
        }
    }
    return hash;
}
bool valid_point(const FiveTrajectory_Point& p)
{
    double q[5];
    for (unsigned i=0;i<5;++i) {
        const auto& limit=g_five_trajectory_limits[i];
        q[i]=p.position_deg[i];
        if (!std::isfinite(q[i]) || !std::isfinite(p.velocity_rad_s[i]) ||
            !std::isfinite(p.acceleration_rad_s2[i]) ||
            std::abs(p.velocity_rad_s[i])>limit.velocity_rad_s ||
            std::abs(p.velocity_rad_s[i])>g_motor_can_config[i].vmax ||
            std::abs(p.acceleration_rad_s2[i])>limit.acceleration_rad_s2) { return false; }
    }
    return FiveWorkspace_Line(q,q);
}
bool calculate(FiveTrajectory_State *s,const FiveTrajectory_Point& a,
               const FiveTrajectory_Point& b,unsigned index)
{
    auto& e=engine(s).legacy;
    auto& in=e.input;
    in.control_interface=ruckig::ControlInterface::Position;
    in.synchronization=ruckig::Synchronization::Time;
    in.duration_discretization=ruckig::DurationDiscretization::Discrete;
    in.minimum_duration=(b.at_ms-a.at_ms)*.001;
    for (unsigned i=0;i<5;++i) {
        const auto& limit=g_five_trajectory_limits[i];
        if (!std::isfinite(limit.velocity_rad_s) || limit.velocity_rad_s<=0 ||
            limit.velocity_rad_s>g_motor_can_config[i].vmax ||
            !std::isfinite(limit.acceleration_rad_s2) || limit.acceleration_rad_s2<=0 ||
            !std::isfinite(limit.jerk_rad_s3) || limit.jerk_rad_s3<=0) { return false; }
        in.current_position[i]=a.position_deg[i]*rad;
        in.current_velocity[i]=a.velocity_rad_s[i];
        in.current_acceleration[i]=a.acceleration_rad_s2[i];
        in.target_position[i]=b.position_deg[i]*rad;
        in.target_velocity[i]=b.velocity_rad_s[i];
        in.target_acceleration[i]=b.acceleration_rad_s2[i];
        in.max_velocity[i]=limit.velocity_rad_s;
        in.max_acceleration[i]=limit.acceleration_rad_s2;
        in.max_jerk[i]=limit.jerk_rad_s3;
    }
    /* Ruckig can brake an already-moving start back inside planning limits.
     * Do not reintroduce the removed instantaneous-rest admission gate. */
    if (!in.validate<false>(false,true) ||
        e.planner.calculate(in,e.segments[index])!=ruckig::Result::Working) { return false; }
    const double milliseconds=e.segments[index].get_duration()*1000;
    if (!std::isfinite(milliseconds) || milliseconds<1 || milliseconds>120001) { return false; }
    const auto duration=static_cast<uint32_t>(std::llround(milliseconds));
    if (duration<2 || duration>120000 || std::abs(milliseconds-duration)>1e-5 || duration%2) {
        return false;
    }
    std::array<ruckig::Bound,5> bounds;
    e.segments[index].get_position_extrema(bounds);
    double from[5],to[5],lo[5],hi[5];
    for (unsigned i=0;i<5;++i) {
        from[i]=a.position_deg[i];to[i]=b.position_deg[i];
        lo[i]=bounds[i].min/rad;hi[i]=bounds[i].max/rad;
    }
    if (!FiveWorkspace_TrajectoryBounds(from,to,lo,hi)) { return false; }
    s->segment_ms[index]=duration;
    return true;
}
bool common_point(const FiveTrajectory_State *s,const FiveTrajectory_Point& p)
{
    if (!s->count) {
        if (p.at_ms!=2) { return false; }
        for (unsigned i=0;i<5;++i) {
            if (p.velocity_rad_s[i]!=0 || p.acceleration_rad_s2[i]!=0) { return false; }
        }
        return true;
    }
    const auto& curve=engine(s).cruise.curve;
    const auto value=curve.sample(p.at_ms*.001);
    const uint32_t duration=static_cast<uint32_t>(std::ceil(curve.duration*500))*2U;
    if (p.at_ms>duration || (s->count+1==s->expected && p.at_ms!=duration)) { return false; }
    for (unsigned i=0;i<5;++i) {
        const double ratio=2*s->program.amplitude_rad[i];
        if (std::abs(p.position_deg[i]-(s->points[0].position_deg[i]+ratio*value[0]/rad))>1e-4 ||
            std::abs(p.velocity_rad_s[i]-ratio*value[1])>2e-6 ||
            std::abs(p.acceleration_rad_s2[i]-ratio*value[2])>2e-5) { return false; }
    }
    return true;
}
/* Septic endpoint correction captures actual v0 without a rest-speed gate:
 * f=u-20u^4+45u^5-36u^6+10u^7, correction=v0*T*f(t/T).
 * q/v/a/j corrections are zero at the entry end. Convex-hull bounds from
 * 32-way Bernstein subdivision are rounded OUTWARDS below; tests reproduce
 * them. Do not substitute a clipped/zeroed measured velocity. */
constexpr double correction_q=.227,correction_v=1.,correction_a=5.034,correction_j=26.645;
bool common_start(FiveTrajectory_State *s,const FiveTrajectory_Point& origin)
{
    const auto& curve=engine(s).cruise.curve;
    const auto& p=s->program;
    const double entry=curve.entry_duration;
    double from[5],to[5],lo[5],hi[5];
    bool any=false;
    for (unsigned i=0;i<5;++i) {
        const double ratio=std::abs(2*p.amplitude_rad[i]),v0=std::abs(origin.velocity_rad_s[i]);
        const auto& limit=g_five_trajectory_limits[i];
        const double cruise=ratio*curve.cruise_velocity;
        if ((ratio>0 && cruise<g_five_trajectory_cruise_floor_rad_s) ||
            cruise+correction_v*v0>limit.velocity_rad_s ||
            ratio*curve.peak_acceleration>limit.acceleration_rad_s2 ||
            ratio*curve.entry_acceleration_bound(p.velocity_rad_s,p.acceleration_rad_s2,p.jerk_rad_s3)+
                correction_a*v0/entry>limit.acceleration_rad_s2 ||
            ratio*curve.peak_jerk+correction_j*v0/(entry*entry)>limit.jerk_rad_s3) { return false; }
        any|=ratio>0;
        from[i]=to[i]=origin.position_deg[i];
        const double margin=(std::abs(p.amplitude_rad[i])+correction_q*v0*entry)/rad;
        lo[i]=from[i]-margin;hi[i]=from[i]+margin;
    }
    return any && FiveWorkspace_TrajectoryBounds(from,to,lo,hi);
}
}

void FiveTrajectory_EncodeProgram(uint8_t bytes[44],const FiveTrajectory_Program *p)
{
    uint32_t words[11]={p->kind,p->cycles};
    const float fields[]={p->amplitude_rad[0],p->amplitude_rad[1],p->amplitude_rad[2],
        p->amplitude_rad[3],p->amplitude_rad[4],p->velocity_rad_s,p->acceleration_rad_s2,
        p->jerk_rad_s3,p->half_window_s};
    for (unsigned i=0;i<9;++i) { std::memcpy(words+2+i,fields+i,4); }
    for (unsigned i=0;i<44;++i) { bytes[i]=static_cast<uint8_t>(words[i/4]>>(8*(i%4))); }
}
void FiveTrajectory_DecodeProgram(FiveTrajectory_Program *p,const uint8_t bytes[44])
{
    uint32_t words[11]{};
    for (unsigned i=0;i<44;++i) { words[i/4]|=static_cast<uint32_t>(bytes[i])<<(8*(i%4)); }
    p->kind=words[0];p->cycles=words[1];
    float fields[9];for (unsigned i=0;i<9;++i) { std::memcpy(fields+i,words+2+i,4); }
    std::memcpy(p->amplitude_rad,fields,20);p->velocity_rad_s=fields[5];
    p->acceleration_rad_s2=fields[6];p->jerk_rad_s3=fields[7];p->half_window_s=fields[8];
}
bool FiveTrajectory_ValidateProgram(const FiveTrajectory_Program *p)
{
    if (!p || p->kind>FIVE_TRAJECTORY_CSV_RESET) { return false; }
    uint8_t bytes[44];FiveTrajectory_EncodeProgram(bytes,p);
    if (p->kind==FIVE_TRAJECTORY_CSV_RESET) {
        if (p->cycles!=1) { return false; }
        for (unsigned i=8;i<44;++i) { if (bytes[i]) { return false; } }
        return true;
    }
    if (!p->kind) {
        for (uint8_t byte:bytes) { if (byte) { return false; } }
        return true;
    }
    if (!p->cycles || p->cycles>32) { return false; }
    const float values[]={p->amplitude_rad[0],p->amplitude_rad[1],p->amplitude_rad[2],
        p->amplitude_rad[3],p->amplitude_rad[4],p->velocity_rad_s,p->acceleration_rad_s2,
        p->jerk_rad_s3,p->half_window_s};
    for (float value:values) { if (!std::isfinite(value)) { return false; } }
    return p->velocity_rad_s>0 && p->acceleration_rad_s2>0 && p->jerk_rad_s3>0 &&
        p->half_window_s>0 && p->half_window_s<=1;
}
uint32_t FiveTrajectory_ProgramHash(const FiveTrajectory_Program *p)
{
    uint32_t h=2166136261U;
    if (p && p->kind) {
        uint8_t bytes[44];FiveTrajectory_EncodeProgram(bytes,p);
        for (uint8_t byte:bytes) { h=(h^byte)*16777619U; }
    }
    return h;
}

void FiveTrajectory_EncodePoint(uint8_t bytes[64],const FiveTrajectory_Point *p)
{
    uint32_t words[16];words[0]=p->at_ms;
    for (unsigned i=0;i<15;++i) {
        const float *v=i<5 ? p->position_deg : i<10 ? p->velocity_rad_s : p->acceleration_rad_s2;
        std::memcpy(&words[i+1],&v[i%5],4);
    }
    for (unsigned i=0;i<64;++i) { bytes[i]=static_cast<uint8_t>(words[i/4]>>(8*(i%4))); }
}
void FiveTrajectory_DecodePoint(FiveTrajectory_Point *p,const uint8_t bytes[64])
{
    uint32_t words[16]{};
    for (unsigned i=0;i<64;++i) { words[i/4]|=static_cast<uint32_t>(bytes[i])<<(8*(i%4)); }
    p->at_ms=words[0];
    for (unsigned i=0;i<15;++i) {
        float *v=i<5 ? p->position_deg : i<10 ? p->velocity_rad_s : p->acceleration_rad_s2;
        std::memcpy(&v[i%5],&words[i+1],4);
    }
}
bool FiveTrajectory_ValidatePoint(const FiveTrajectory_Point *p,uint32_t previous,bool last)
{
    if (!p || p->at_ms>120000U || p->at_ms<previous+2U || !valid_point(*p)) { return false; }
    if (last) {
        if (p->at_ms<100U) { return false; }
        for (unsigned i=0;i<5;++i) {
            if (p->velocity_rad_s[i]!=0 || p->acceleration_rad_s2[i]!=0) { return false; }
        }
    }
    return true;
}
bool FiveTrajectory_ValidateProgramPoint(const FiveTrajectory_Point *p,uint32_t previous,
                                         bool last,const FiveTrajectory_Program *program)
{
    if (!FiveTrajectory_ValidateProgram(program)) { return false; }
    if (program->kind!=FIVE_TRAJECTORY_CSV_RESET) {
        return FiveTrajectory_ValidatePoint(p,previous,last);
    }
    if (!p || p->at_ms>120000 || p->at_ms<previous+2 || (last && p->at_ms<100)) { return false; }
    for (unsigned i=0;i<5;++i) {
        if (!std::isfinite(p->position_deg[i]) || !std::isfinite(p->velocity_rad_s[i]) ||
            std::abs(p->velocity_rad_s[i])>g_five_trajectory_limits[i].velocity_rad_s ||
            !std::isfinite(p->acceleration_rad_s2[i]) ||
            std::abs(p->acceleration_rad_s2[i])>g_five_trajectory_limits[i].acceleration_rad_s2 ||
            (last && (p->velocity_rad_s[i]!=0 || p->acceleration_rad_s2[i]!=0))) { return false; }
    }
    return true;
}
bool FiveTrajectory_RelativePoint(FiveTrajectory_Point *out,const FiveTrajectory_Point *point,
                                  const FiveTrajectory_Point *first,const double origin[5])
{
    if (!out || !point || !first || !origin) { return false; }
    FiveTrajectory_Point next=*point;
    for (unsigned i=0;i<5;++i) {
        const double q=origin[i]+(static_cast<double>(point->position_deg[i])-first->position_deg[i]);
        if (!std::isfinite(origin[i]) || !std::isfinite(q)) { return false; }
        next.position_deg[i]=static_cast<float>(q);
        if (!std::isfinite(next.position_deg[i])) { return false; }
    }
    *out=next;return true;
}
void FiveTrajectory_Cancel(FiveTrajectory_State *s)
{
    if (!s) { return; }
    s->uploading=s->active=s->prepared=false;s->expected=s->count=s->pending_mask=0;
    s->start_ms=s->checksum=s->duration_ms=0;
    s->program={};
    std::memset(s->segment_ms,0,sizeof s->segment_ms);
}
bool FiveTrajectory_Begin(FiveTrajectory_State *s,unsigned count)
{
    const FiveTrajectory_Program legacy{};
    return FiveTrajectory_BeginProgram(s,count,&legacy);
}
bool FiveTrajectory_BeginProgram(FiveTrajectory_State *s,unsigned count,const FiveTrajectory_Program *p)
{
    if (!s || s->active || !count || count>FIVE_TRAJECTORY_CAPACITY ||
        !FiveTrajectory_ValidateProgram(p) || (p->kind && count<2)) { return false; }
    if (p->kind!=FIVE_TRAJECTORY_CSV_RESET && count>FIVE_TRAJECTORY_RUCKIG_CAPACITY) { return false; }
    const FiveTrajectory_Program requested=*p;p=&requested; /* Allows &state->program. */
    FiveTrajectory_Cancel(s);
    if (!s->initialized || s->engine_kind!=p->kind) {
        if (s->initialized) {
            if (s->engine_kind==FIVE_TRAJECTORY_CSV_RESET) { engine(s).csv.~FiveCSV(); }
            else if (s->engine_kind) { engine(s).cruise.~CruiseEngine(); }
            else { engine(s).legacy.~LegacyEngine(); }
        } else { ::new (static_cast<void *>(s->engine.bytes)) Engine; }
        if (p->kind==FIVE_TRAJECTORY_CSV_RESET) { ::new (static_cast<void *>(&engine(s).csv)) FiveCSV{}; }
        else if (p->kind) { ::new (static_cast<void *>(&engine(s).cruise)) CruiseEngine{}; }
        else { ::new (static_cast<void *>(&engine(s).legacy)) LegacyEngine{}; }
        s->initialized=true;
        s->engine_kind=p->kind;
    }
    s->program=*p;
    if (p->kind==FIVE_TRAJECTORY_COMMON_PROGRESS && !engine(s).cruise.curve.build(p->velocity_rad_s,p->acceleration_rad_s2,
            p->jerk_rad_s3,p->half_window_s,p->cycles)) {
        FiveTrajectory_Cancel(s);return false;
    }
    s->expected=count;s->uploading=true;s->checksum=FiveTrajectory_ProgramHash(p);
    return true;
}
bool FiveTrajectory_Set(FiveTrajectory_State *s,unsigned axis,unsigned derivative,float value)
{
    if (!s || !s->uploading || s->count>=s->expected || axis>=5 ||
        derivative>=3 || !std::isfinite(value)) { return false; }
    float *values=derivative==0 ? s->pending.position_deg :
        derivative==1 ? s->pending.velocity_rad_s : s->pending.acceleration_rad_s2;
    values[axis]=value;s->pending_mask|=1U<<(5*derivative+axis);
    return true;
}
bool FiveTrajectory_Append(FiveTrajectory_State *s,uint32_t at)
{
    if (!s || s->pending_mask!=all_components) { return false; }
    FiveTrajectory_Point next=s->pending;next.at_ms=at;
    return FiveTrajectory_AppendPoint(s,&next);
}
bool FiveTrajectory_AppendPoint(FiveTrajectory_State *s,const FiveTrajectory_Point *point)
{
    if (!s || !point || !s->uploading || s->count>=s->expected ||
        !FiveTrajectory_ValidateProgramPoint(point,s->count ? s->points[s->count-1].at_ms : 0,
                                      s->count+1==s->expected,&s->program)) { return false; }
    const FiveTrajectory_Point& next=*point;
    if (s->program.kind==FIVE_TRAJECTORY_CSV_RESET) {
        if (!s->count) {
            if (next.at_ms!=2) { return false; }
            for (unsigned i=0;i<5;++i) {
                if (next.velocity_rad_s[i]!=0 || next.acceleration_rad_s2[i]!=0) { return false; }
            }
        } else if (!engine(s).csv.append(s->points[0],s->points[s->count-1],next,s->count-1)) {
            return false;
        }
    } else if (s->program.kind) {
        if (!common_point(s,next)) { return false; }
        s->segment_ms[s->count]=next.at_ms-(s->count ? s->points[s->count-1].at_ms : 0);
    } else if (s->count && !calculate(s,s->points[s->count-1],next,s->count)) { return false; }
    s->points[s->count++]=next;s->checksum=point_hash(s->checksum,next);
    s->pending_mask=0;s->prepared=false;
    return true;
}
bool FiveTrajectory_PrepareStart(FiveTrajectory_State *s,const FiveMIT_State *x)
{
    if (!s || !x || !s->uploading || s->count!=s->expected || s->pending_mask ||
        !s->count || s->points[s->count-1].at_ms<100U) { return false; }
    s->prepared=false;
    FiveTrajectory_Point origin{};
    for (unsigned i=0;i<5;++i) {
        if (!std::isfinite(x->software_deg[i]) || !std::isfinite(x->velocity_rad_s[i])) {
            return false;
        }
        origin.position_deg[i]=static_cast<float>(x->software_deg[i]);
        origin.velocity_rad_s[i]=x->velocity_rad_s[i];
    }
    if (s->program.kind==FIVE_TRAJECTORY_CSV_RESET) {
        if (!engine(s).csv.prepare(s->points[0],*x)) { return false; }
        s->origin=origin;s->duration_ms=engine(s).csv.duration();s->prepared=true;
        return true;
    } else if (s->program.kind) {
        if (!common_start(s,origin)) { return false; }
    } else if (!calculate(s,origin,s->points[0],0)) { return false; }
    uint32_t total=0;
    for (unsigned i=0;i<s->count;++i) { total+=s->segment_ms[i]; }
    if (total>120000U) { return false; }
    s->origin=origin;s->duration_ms=total;s->prepared=true;
    return true;
}
bool FiveTrajectory_HostSpeedAllowed(const FiveTrajectory_State *s,double floor)
{
    if (s->program.kind==FIVE_TRAJECTORY_CSV_RESET) {
        return engine(s).csv.play_speed_allowed(floor);
    }
    /* Common-progress already checks every moving axis against its own
     * existing, stricter cruise floor. Witness points are not separate moves. */
    if (s->program.kind==FIVE_TRAJECTORY_COMMON_PROGRESS) { return true; }
    for (unsigned index=0;index<s->count;++index) {
        const auto& b=s->points[index];
        const auto& a=index ? s->points[index-1] : s->origin;
        const auto profiles=engine(s).legacy.segments[index].get_profiles();
        for (unsigned i=0;i<5;++i) {
            // A rest anchor within one feedback code is measured-state capture.
            const double delta=std::abs(double(b.position_deg[i])-a.position_deg[i])*rad;
            if ((!index && delta<=2.*g_motor_can_config[i].pmax/UINT16_MAX &&
                 b.velocity_rad_s[i]==0 && b.acceleration_rad_s2[i]==0) ||
                (delta==0 && a.velocity_rad_s[i]==0 && b.velocity_rad_s[i]==0 &&
                 a.acceleration_rad_s2[i]==0 && b.acceleration_rad_s2[i]==0)) { continue; }
            const auto& p=profiles[0][i];
            double peak=std::max(std::abs(a.velocity_rad_s[i]),std::abs(b.velocity_rad_s[i]));
            for (unsigned k=0;k<p.t.size();++k) {
                if (p.t[k]<=0) { continue; }
                peak=std::max({peak,std::abs(p.v[k]),std::abs(p.v[k+1])});
                if (p.j[k]!=0) {
                    const double t=-p.a[k]/p.j[k];
                    if (t>0 && t<p.t[k]) { peak=std::max(peak,std::abs(p.v[k]+.5*p.a[k]*t)); }
                }
            }
            if (peak<floor) { return false; }
        }
    }
    return true;
}
bool FiveTrajectory_Start(FiveTrajectory_State *s,uint32_t now)
{
    if (!s || !s->uploading || !s->prepared || s->active) { return false; }
    s->start_ms=now;s->active=true;s->uploading=false;
    return true;
}
bool FiveTrajectory_Active(const FiveTrajectory_State *s) { return s && s->active; }
uint32_t FiveTrajectory_KnotTime(const FiveTrajectory_State *s,unsigned index)
{
    if (!s || index>=s->count) { return 0; }
    if (s->program.kind==FIVE_TRAJECTORY_CSV_RESET) {
        return s->prepared ? engine(s).csv.knot(index) : 0;
    }
    uint32_t elapsed=0;
    for (unsigned k=0;k<=index;++k) { elapsed+=s->segment_ms[k]; }
    return elapsed;
}
FiveTrajectory_Status FiveTrajectory_StatusNow(const FiveTrajectory_State *s)
{
    FiveTrajectory_Status out{};
    if (s) {
        out.expected=s->expected;out.count=s->count;out.start_ms=s->start_ms;
        out.duration_ms=s->duration_ms;out.checksum=s->checksum;
        out.uploading=s->uploading;out.active=s->active;
        out.program=s->program;
        uint32_t elapsed=0;
        for (unsigned i=0;i<s->count && i<FIVE_TRAJECTORY_RUCKIG_CAPACITY;++i) {
            elapsed+=s->segment_ms[i];out.knot_ms[i]=elapsed;
        }
        if (s->active) {
            std::memcpy(out.origin_deg,s->origin.position_deg,sizeof out.origin_deg);
            std::memcpy(out.origin_velocity_rad_s,s->origin.velocity_rad_s,
                        sizeof out.origin_velocity_rad_s);
            if (s->program.kind==FIVE_TRAJECTORY_CSV_RESET) {
                engine(s).csv.status(out,s->points);
            }
        }
    }
    return out;
}
bool FiveTrajectory_Sample(const FiveTrajectory_State *s,uint32_t elapsed,FiveMIT_Reference *out)
{
    if (!s || !out || !s->active || !s->count) { return false; }
    if (s->program.kind==FIVE_TRAJECTORY_CSV_RESET) {
        FiveMIT_Reference next{};engine(s).csv.sample(elapsed,next);*out=next;return true;
    }
    if (s->program.kind) {
        const auto& curve=engine(s).cruise.curve;
        const double time=elapsed*.001,entry=curve.entry_duration;
        const auto scalar=curve.sample(time);
        const double u=std::min(1.,time/entry),u2=u*u,u3=u2*u,u4=u3*u;
        const double f=u-20*u4+45*u4*u-36*u4*u2+10*u4*u3;
        const double df=1-80*u3+225*u4-216*u4*u+70*u4*u2;
        const double ddf=-240*u2+900*u3-1080*u4+420*u4*u;
        FiveMIT_Reference next{};
        for (unsigned i=0;i<5;++i) {
            const double ratio=2*s->program.amplitude_rad[i],v0=s->origin.velocity_rad_s[i];
            next.position_deg[i]=s->origin.position_deg[i]+(ratio*scalar[0]+v0*entry*f)/rad;
            next.velocity_rad_s[i]=static_cast<float>(ratio*scalar[1]+v0*df);
            next.acceleration_rad_s2[i]=static_cast<float>(ratio*scalar[2]+v0*ddf/entry);
        }
        *out=next;return true;
    }
    unsigned index=0;uint32_t start=0;
    while (index+1<s->count && elapsed>start+s->segment_ms[index]) {
        start+=s->segment_ms[index++];
    }
    const auto& target=s->points[index];
    const FiveTrajectory_Point& from=index ? s->points[index-1] : s->origin;
    FiveMIT_Reference next{};
    if (elapsed==start || elapsed>=start+s->segment_ms[index]) {
        const auto& p=elapsed==start ? from : target;
        for (unsigned i=0;i<5;++i) {
            next.position_deg[i]=p.position_deg[i];next.velocity_rad_s[i]=p.velocity_rad_s[i];
            next.acceleration_rad_s2[i]=p.acceleration_rad_s2[i];
        }
    } else {
        std::array<double,5> q,v,a;
        engine(s).legacy.segments[index].at_time((elapsed-start)*.001,q,v,a);
        for (unsigned i=0;i<5;++i) {
            if (!std::isfinite(q[i]) || !std::isfinite(v[i]) || !std::isfinite(a[i])) { return false; }
            next.position_deg[i]=q[i]/rad;next.velocity_rad_s[i]=static_cast<float>(v[i]);
            next.acceleration_rad_s2[i]=static_cast<float>(a[i]);
        }
    }
    *out=next;return true;
}
bool FiveTrajectory_Tick(FiveTrajectory_State *s,uint32_t elapsed,const FiveMIT_State *x,
                         FiveMIT_Reference *out,bool *finished)
{
    if (!s || !x || !out || !finished || !s->active || !s->count) { return false; }
    FiveMIT_Reference next{};bool done=false;
    if (s->program.kind==FIVE_TRAJECTORY_CSV_RESET) {
        if (!engine(s).csv.tick(elapsed,*x,next,done)) { return false; }
        s->duration_ms=engine(s).csv.duration();
    } else {
        if (!FiveTrajectory_Sample(s,elapsed,&next)) { return false; }
        done=elapsed>=s->duration_ms;
    }
    *out=next;*finished=done;return true;
}
