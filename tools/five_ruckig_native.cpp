/* Host-only bridge: same five-axis Mode/config/Ruckig as the MCU, no device IO.
 * Caller owns aligned zero-initialized state memory; never copies a live state. */
#include "five_trajectory.h"
#include "motor_config.h"
#include <cstddef>
#include <cstring>
#ifdef _WIN32
#define EXPORT extern "C" __declspec(dllexport)
#else
#define EXPORT extern "C" __attribute__((visibility("default")))
#endif
FDCAN_HandleTypeDef hfdcan1{},hfdcan2{};
EXPORT std::size_t FiveRuckig_StateBytes() { return sizeof(FiveTrajectory_State); }
EXPORT uint32_t FiveRuckig_Version() { return FIVE_TRAJECTORY_VERSION; }
EXPORT uint32_t FiveRuckig_ProgramVersion() { return FIVE_TRAJECTORY_PROGRAM_VERSION; }
EXPORT void FiveRuckig_DefaultProgram(uint8_t bytes[44])
{ FiveTrajectory_EncodeProgram(bytes,&g_five_trajectory_common_default); }
EXPORT bool FiveRuckig_PrepareProgram(void *memory,const double origin[5],const double velocity[5],
    const FiveTrajectory_Point *points,unsigned count,const FiveTrajectory_Program *program,
    uint32_t *duration,uint32_t *knots)
{
    if (!memory || !origin || !velocity || !points || !duration || !knots ||
        !FiveTrajectory_ValidateProgram(program)) { return false; }
    auto *s=static_cast<FiveTrajectory_State *>(memory);
    if (!FiveTrajectory_BeginProgram(s,count,program)) { return false; }
    for (unsigned k=0;k<count;++k) {
        if (!FiveTrajectory_AppendPoint(s,points+k)) { return false; }
    }
    FiveMIT_State x{};std::memcpy(x.software_deg,origin,sizeof x.software_deg);
    for (unsigned i=0;i<5;++i) { x.velocity_rad_s[i]=static_cast<float>(velocity[i]); }
    if (!FiveTrajectory_PrepareStart(s,&x) || !FiveTrajectory_Start(s,0)) { return false; }
    const auto status=FiveTrajectory_StatusNow(s);
    *duration=status.duration_ms;
    for (unsigned k=0;k<count;++k) { knots[k]=FiveTrajectory_KnotTime(s,k); }
    return true;
}
EXPORT bool FiveRuckig_Prepare(void *memory,const double origin[5],const double velocity[5],
    const FiveTrajectory_Point *points,unsigned count,uint32_t *duration,uint32_t *knots)
{
    if (!memory || !origin || !velocity || !points || !duration || !knots) { return false; }
    auto *s=static_cast<FiveTrajectory_State *>(memory);
    if (!FiveTrajectory_Begin(s,count)) { return false; }
    for (unsigned k=0;k<count;++k) {
        for (unsigned d=0;d<3;++d) {
            const float *v=d==0 ? points[k].position_deg :
                d==1 ? points[k].velocity_rad_s : points[k].acceleration_rad_s2;
            for (unsigned i=0;i<5;++i) { if (!FiveTrajectory_Set(s,i,d,v[i])) { return false; } }
        }
        if (!FiveTrajectory_Append(s,points[k].at_ms)) { return false; }
    }
    FiveMIT_State x{};std::memcpy(x.software_deg,origin,sizeof x.software_deg);
    for (unsigned i=0;i<5;++i) { x.velocity_rad_s[i]=static_cast<float>(velocity[i]); }
    if (!FiveTrajectory_PrepareStart(s,&x) || !FiveTrajectory_Start(s,0)) { return false; }
    const auto status=FiveTrajectory_StatusNow(s);
    *duration=status.duration_ms;
    for (unsigned k=0;k<count;++k) { knots[k]=FiveTrajectory_KnotTime(s,k); }
    return true;
}
EXPORT bool FiveRuckig_SampleBatch(const void *memory,const uint32_t *ms,std::size_t count,
                                  double *q,double *v,double *a)
{
    if (!memory || !ms || !q || !v || !a) { return false; }
    for (std::size_t k=0;k<count;++k) {
        FiveMIT_Reference sample{};
        if (!FiveTrajectory_Sample(static_cast<const FiveTrajectory_State *>(memory),ms[k],&sample)) {
            return false;
        }
        for (unsigned i=0;i<5;++i) {
            q[5*k+i]=sample.position_deg[i];v[5*k+i]=sample.velocity_rad_s[i];
            a[5*k+i]=sample.acceleration_rad_s2[i];
        }
    }
    return true;
}
EXPORT void FiveRuckig_Limits(double *limits)
{
    for (unsigned i=0;i<5;++i) {
        limits[3*i]=g_five_trajectory_limits[i].velocity_rad_s;
        limits[3*i+1]=g_five_trajectory_limits[i].acceleration_rad_s2;
        limits[3*i+2]=g_five_trajectory_limits[i].jerk_rad_s3;
    }
}
/* Host-only feedback lifecycle fixture. -1=failure, low byte=CSV stage,
 * bit8=finished, bit9=confirmed actual PLAY timing. No device operations. */
EXPORT int FiveRuckig_Tick(void *memory,uint32_t elapsed,const double position[5],
    const double velocity[5],double q[5],double v[5],double a[5],uint32_t *duration)
{
    if (!memory || !position || !velocity || !q || !v || !a || !duration) { return -1; }
    auto *state=static_cast<FiveTrajectory_State *>(memory);
    FiveMIT_State measured{};std::memcpy(measured.software_deg,position,sizeof measured.software_deg);
    for (unsigned i=0;i<5;++i) { measured.velocity_rad_s[i]=static_cast<float>(velocity[i]); }
    FiveMIT_Reference sample{};bool done=false;
    if (!FiveTrajectory_Tick(state,elapsed,&measured,&sample,&done)) { return -1; }
    for (unsigned i=0;i<5;++i) {
        q[i]=sample.position_deg[i];v[i]=sample.velocity_rad_s[i];a[i]=sample.acceleration_rad_s2[i];
    }
    const auto status=FiveTrajectory_StatusNow(state);
    *duration=status.duration_ms;
    return status.stage|(done ? 256:0)|(status.timing_confirmed ? 512:0);
}
