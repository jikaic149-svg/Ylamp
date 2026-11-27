#include "five_trajectory.h"
/* Initial active-path smoothness budgets, SI units. .8 rad/s is within the
 * previous speed-identification range; a/j are planning choices (about .2s
 * acceleration rise), NOT identified actuator ratings or verified tracking.
 * Independent of Move/Speed/drag/KEY gains, G/F/M/C and existing Nm ceilings.
 * The host evaluates the complete retimed path before any explicit commit. */
const FiveTrajectory_Limit g_five_trajectory_limits[5] = {
    {.8,2,10}, {.8,2,10}, {.8,4,20}, {.8,2,10}, {.8,4,20}
};
/* Offline-validated candidate FAMILY, not new actuator ratings/feedback gains.
 * Stored explicitly in W25Q64 v2; changing this default never rewrites flash.
 * 3 cycles for KEY; the same descriptor supports longer finite active tests. */
const FiveTrajectory_Program g_five_trajectory_common_default = {
    1,3,{.5f,.2f,-.4f,-.5f,-.18f},.52f,2.f,5.f,.08f
};
const double g_five_trajectory_cruise_floor_rad_s=.16;
