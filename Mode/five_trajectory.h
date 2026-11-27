#ifndef YLAMP_FIVE_TRAJECTORY_H
#define YLAMP_FIVE_TRAJECTORY_H
#include "five_mit.h"

#ifdef __cplusplus
extern "C" {
#endif
enum { FIVE_TRAJECTORY_CAPACITY=32 };
#define FIVE_TRAJECTORY_VERSION 0x594c5302U
#define FIVE_TRAJECTORY_PROGRAM_VERSION 0x594c5303U
enum { FIVE_TRAJECTORY_RUCKIG=0, FIVE_TRAJECTORY_COMMON_PROGRESS=1,
       FIVE_TRAJECTORY_PROGRAM_BYTES=44 };
/* Explicitly selected finite common-progress program. The first stored point
 * is the rest anchor at 2ms; subsequent q/v/a points witness the native curve,
 * not independently replanned commands. amplitude is signed joint half-span.
 * The scalar x spans +/-0.5 rad, so joint ratio=2*amplitude_rad.
 * All-zero program retains the original 32-state Ruckig contract. */
typedef struct {
    uint32_t kind,cycles;
    float amplitude_rad[5],velocity_rad_s,acceleration_rad_s2,jerk_rad_s3,half_window_s;
} FiveTrajectory_Program;
extern const FiveTrajectory_Program g_five_trajectory_common_default;
extern const double g_five_trajectory_cruise_floor_rad_s;
typedef struct { double velocity_rad_s, acceleration_rad_s2, jerk_rad_s3; } FiveTrajectory_Limit;
/* Both active planners; not drag/KEY gains, protocol limits or ratings. */
extern const FiveTrajectory_Limit g_five_trajectory_limits[5];
/* Explicit wire units: relative milliseconds, software degrees, rad/s, rad/s^2.
 * This is an in-memory object, NOT a packed wire format. */
typedef struct {
    uint32_t at_ms;
    float position_deg[5], velocity_rad_s[5], acceleration_rad_s2[5];
} FiveTrajectory_Point;
typedef struct {
    /* Mode-owned: task callers use the functions below, not these members. */
    FiveTrajectory_Point points[FIVE_TRAJECTORY_CAPACITY], origin, pending;
    unsigned expected, count, pending_mask;
    uint32_t start_ms, checksum, duration_ms, segment_ms[FIVE_TRAJECTORY_CAPACITY];
    bool uploading, active, initialized, prepared;
    FiveTrajectory_Program program;
    uint32_t engine_kind;
    /* Caller-owned static storage, placement constructed on planner changes.
     * Never copy a live state. The board places the bounded state in AXI SRAM;
     * no heap/cloud or planning in the running sample path. */
    union { double alignment; unsigned char bytes[120*1024]; } engine;
} FiveTrajectory_State;
typedef struct {
    unsigned expected, count;
    uint32_t start_ms, duration_ms, checksum;
    uint32_t knot_ms[FIVE_TRAJECTORY_CAPACITY];
    float origin_deg[5], origin_velocity_rad_s[5];
    bool uploading, active;
    FiveTrajectory_Program program;
} FiveTrajectory_Status;

/* Staging never changes actuator output. All input is copied; no allocation,
 * hardware, waiting, implicit restart or automatic retry. Cancel invalidates
 * both the incomplete upload and active trajectory. */
void FiveTrajectory_Cancel(FiveTrajectory_State *state);
bool FiveTrajectory_Begin(FiveTrajectory_State *state,unsigned points);
bool FiveTrajectory_BeginProgram(FiveTrajectory_State *state,unsigned points,
                                 const FiveTrajectory_Program *program);
bool FiveTrajectory_ValidateProgram(const FiveTrajectory_Program *program);
void FiveTrajectory_EncodeProgram(uint8_t bytes[44],const FiveTrajectory_Program *program);
void FiveTrajectory_DecodeProgram(FiveTrajectory_Program *program,const uint8_t bytes[44]);
uint32_t FiveTrajectory_ProgramHash(const FiveTrajectory_Program *program);
bool FiveTrajectory_Set(FiveTrajectory_State *state,unsigned axis,
                        unsigned derivative,float value);
bool FiveTrajectory_Append(FiveTrajectory_State *state,uint32_t relative_ms);
/* Atomically validate and append a complete point, using the same checks as Append. */
bool FiveTrajectory_AppendPoint(FiveTrajectory_State *state,const FiveTrajectory_Point *point);
/* Canonical 64-byte LE point, shared by USB and the external preset store. */
void FiveTrajectory_EncodePoint(uint8_t bytes[64],const FiveTrajectory_Point *point);
void FiveTrajectory_DecodePoint(FiveTrajectory_Point *point,const uint8_t bytes[64]);
bool FiveTrajectory_ValidatePoint(const FiveTrajectory_Point *point,uint32_t previous_ms,bool last);
/* q_out = captured_origin + (template_q - first_q); v/a/time unchanged.
 * No workspace clamp or admission bypass; AppendPoint validates the result.
 * Output unchanged on nonfinite input. Allows aliased point/first/output. */
bool FiveTrajectory_RelativePoint(FiveTrajectory_Point *out,const FiveTrajectory_Point *point,
                                 const FiveTrajectory_Point *first,const double origin_deg[5]);
/* Legacy: Append precomputes one interior segment. PrepareStart computes the
 * actual-origin -> first target segment, before the owner starts its clock.
 * All segments use local five-DOF Ruckig, synchronized q/v/a and finite v/a/j.
 * Requested times are MINIMUM section durations; actual rounded 2ms durations
 * are reported. No calculation or entry ramp restart at an interior knot.
 * Capture measured initial q/v (initial a unknown -> 0); final v/a are zero.
 * Interior supplied v/a are retained. Position extrema
 * keep original travel/inset, not just endpoints. Not collision clearance.
 * Common-progress: BeginProgram constructs the complete analytic curve;
 * Append verifies its stored q/v/a witnesses. PrepareStart captures actual
 * q/v, adds a C3 finite initial-v correction and checks bounded v/a/j/travel.
 * No independent replanning or restart at witness points. Its 2ms first
 * marker is the template rest anchor, not a motor-rest admission condition. */
bool FiveTrajectory_PrepareStart(FiveTrajectory_State *state,const FiveMIT_State *measured);
bool FiveTrajectory_Start(FiveTrajectory_State *state,uint32_t now_ms);
bool FiveTrajectory_Active(const FiveTrajectory_State *state);
FiveTrajectory_Status FiveTrajectory_StatusNow(const FiveTrajectory_State *state);
/* Exact selected-profile sampling at owner time, 500 Hz on the board.
 * Final sample holds the last q with zero v/a. No entry blend per knot.
 * Output unchanged on failure. */
bool FiveTrajectory_Sample(const FiveTrajectory_State *state,uint32_t elapsed_ms,
                           FiveMIT_Reference *out);
#ifdef __cplusplus
}
#endif
#endif
