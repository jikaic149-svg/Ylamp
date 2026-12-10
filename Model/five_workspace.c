#include "five_workspace.h"
#include "five_dynamics.h"
#include "five_coordinates.h"
#include "joint_coordinates.h"
#include "five_motion.h"
#include <math.h>

/* User-requested per-axis admission, not a collision certificate. The old
 * J1=0 table and +/-5-degree yaw box are retained as offline evidence only.
 * Preserve measured raw travel, its 1-degree inset and the actual J4 turn. */
#define JOINT_REFERENCE(joint, zero, lower, upper, kind) {(lower)-(zero)+1.0,(upper)-(zero)-1.0},
static const double travel[5][2] = {
#include "joint_references.def"
};
#undef JOINT_REFERENCE
static bool in_travel(const double q[5])
{
    if (!q) { return false; }
    for (int i=0;i<5;++i) {
        if (!(q[i]>=travel[i][0] && q[i]<=travel[i][1])) { return false; }
    }
    return true;
}
bool FiveWorkspace_BoxJ3Band(const double q[5],const double upper[5],double out[2])
{
    if (!out || !in_travel(q) || !in_travel(upper) || q[2]!=upper[2]) { return false; }
    for (int i=0;i<5;++i) { if (q[i]>upper[i]) { return false; } }
    out[0]=travel[2][0];out[1]=travel[2][1];return true;
}
bool FiveWorkspace_J3Band(const double q[5],double out[2])
{
    return FiveWorkspace_BoxJ3Band(q,q,out);
}
bool FiveWorkspace_CollisionClear(const double software_deg[5])
{
    if (!software_deg) { return false; }
    static const float cad_offset[5] = {0.f, J2_CAD, J3_CAD, 0.f, 0.f};
    float q_cad[5];
    for (int i=0;i<5;++i) {
        if (!isfinite(software_deg[i])) { return false; }
        q_cad[i]=JointCoordinates_ModelRadians((float)software_deg[i],cad_offset[i]);
    }
    return FiveDynamics_SelfCollisionClear(q_cad);
}
bool FiveWorkspace_Line(const double a[5],const double b[5])
{
    if (!a || !in_travel(b)) { return false; }
    /* Explicit inward departure from a measured endpoint, never an outward
     * target. Monotone progress stays between start and the inset target. */
    for (int i=0;i<5;++i) {
        if (!(a[i]>=travel[i][0]-1.-FIVE_ENCODER_TOL_DEG &&
              a[i]<=travel[i][1]+1.+FIVE_ENCODER_TOL_DEG)) { return false; }
    }
    /* Onboard lightweight capsule/table self-collision check at target and midpoint. */
    double mid[5];
    for (int i=0;i<5;++i) { mid[i]=.5*(a[i]+b[i]); }
    return FiveWorkspace_CollisionClear(b) && FiveWorkspace_CollisionClear(mid);
}
bool FiveWorkspace_TrajectoryBounds(const double a[5],const double b[5],
                                    const double lo[5],const double hi[5])
{
    if (!lo || !hi || !FiveWorkspace_Line(a,b)) { return false; }
    for (unsigned i=0;i<5;++i) {
        /* Numerical root roundoff only, not a new mechanical margin. */
        if (!isfinite(lo[i]) || !isfinite(hi[i]) || lo[i]>hi[i] ||
            lo[i]<fmin(a[i],travel[i][0])-1e-7 ||
            hi[i]>fmax(a[i],travel[i][1])+1e-7) { return false; }
    }
    return true;
}
bool FiveWorkspace_Place(const double current[5],const double lo[5],
                         const double hi[5],double first[5])
{
    if (!current || !lo || !hi || !first) { return false; }
    double next[5];
    for (unsigned i=0;i<5;++i) {
        const double lower=travel[i][0]-lo[i],upper=travel[i][1]-hi[i];
        if (!isfinite(current[i]) || !isfinite(lo[i]) || !isfinite(hi[i]) ||
            lo[i]>0 || hi[i]<0 || lower>upper) { return false; }
        next[i]=fmax(lower,fmin(upper,current[i]));
    }
    for (unsigned i=0;i<5;++i) { first[i]=next[i]; }
    return true;
}
