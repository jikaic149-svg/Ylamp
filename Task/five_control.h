#ifndef YLAMP_FIVE_CONTROL_H
#define YLAMP_FIVE_CONTROL_H
#include "five_mit.h"
#include "five_trajectory.h"
#include "motor_config.h"

enum { FIVE_ALL = (1U << FIVE_AXES) - 1U };
typedef enum {
    FIVE_WAIT, FIVE_IDLE, /* Pure gravity; legacy wire value 1. */
    FIVE_MOTION, FIVE_POSITION, FIVE_DEGRADED,
    FIVE_IMPEDANCE, FIVE_DRAG = 7 /* Preserve USB phase values; 6 is retired. */
} FivePhase;
enum {
    FIVE_BAD_FEEDBACK=1U, FIVE_BAD_STATE=2U, FIVE_HOT=4U, FIVE_RANGE=8U,
    FIVE_TIMING=16U, FIVE_LIMIT=32U, FIVE_TX=64U, FIVE_TRACK=128U
};
typedef struct {
    FivePhase phase;
    uint8_t fresh, enabled, submitted, limited;
    uint32_t fault, gravity_at, ticks;
    bool gravity_valid;
    DM_Motor_Feedback_t feedback[FIVE_AXES];
    float reference_rad[FIVE_AXES], gravity_nm[FIVE_AXES]; /* G support: J2 candidate + existing J3 trim. */
    float impedance_target_raw_rad[FIVE_AXES];
    uint32_t impedance_test_started_ms, impedance_test_duration_ms;
    uint8_t impedance_test_joint;
} FiveControl_Status;

typedef struct {
    uint32_t tick;
    uint8_t active_submitted_mask;   /* Axes queued by active MIT in this tick. */
    uint8_t fallback_submitted_mask; /* Axes queued by support/gravity fallback in this tick. */
    uint8_t failed_axis;             /* 0=none or pre-send reject; 1..5=first axis whose CAN TX failed. */
    uint8_t active_status;           /* BSP_CAN_Status_t of active TX attempt. */
} FiveControl_TxDiag;

/* Sole motor owner, ordinary app task. All setters are explicit, never from USB ISR. */
bool FiveControl_Init(DM_Motor_t *const motors[FIVE_AXES], uint32_t now);
void FiveControl_Tick(uint32_t now);
const FiveControl_Status *FiveControl_StatusNow(void);
const FiveControl_TxDiag *FiveControl_TxDiagNow(void);
const FiveControl_TxDiag *FiveControl_FaultTxDiagNow(void);
BSP_CAN_Status_t FiveControl_Move(const double target_deg[FIVE_AXES],uint32_t duration_ms);
#define FIVE_HOST_MIN_SPEED_RAD_S .06f
/* Same native MIT owner/gates/effort/hold/exit as Move; finite single-axis reference.
 * joint=1..5; signed rad/s >= floor in magnitude, or zero (no-op when ready).
 * duration_ms >2*ramp_ms >0.
 * Captures all five start positions in the owner, integrates the speed reference
 * analytically and checks its endpoint against original travel. No rest gate. */
BSP_CAN_Status_t FiveControl_Speed(unsigned joint,float velocity_rad_s,
                                  uint32_t duration_ms,uint32_t ramp_ms);
/* One bounded, precomputed Ruckig or explicit common-progress trajectory. Upload preserves idle output;
 * commit captures actual start and uses the SAME Move ownership/gains/G/M/C/
 * torque budgets/hold/fault and KEY/session cancellation. No enable/retry. */
BSP_CAN_Status_t FiveControl_TrajectoryBegin(unsigned points);
BSP_CAN_Status_t FiveControl_TrajectoryBeginProgram(unsigned points,const FiveTrajectory_Program *program);
BSP_CAN_Status_t FiveControl_TrajectorySet(unsigned axis,unsigned derivative,float value);
BSP_CAN_Status_t FiveControl_TrajectoryAppend(uint32_t relative_ms);
BSP_CAN_Status_t FiveControl_TrajectoryAppendPoint(const FiveTrajectory_Point *point);
BSP_CAN_Status_t FiveControl_TrajectoryStart(void);
void FiveControl_TrajectoryDiscard(void); /* Incomplete upload only, never an active move. */
FiveTrajectory_Status FiveControl_TrajectoryStatus(void);
/* Local preset; capture measured q at KEY acceptance, then use q_key +
 * (template_q - template_first_q), retaining all v/a and times. Caller advances
 * at most one staging step per tick. Same selected planner/travel checks as USB.
 * Common-progress uses the freshest q/v at actual start as its true origin;
 * no first-point return detour is inserted after the upload interval.
 * Normal completion and KEY cancellation go to pure G. USB release ignores it. */
BSP_CAN_Status_t FiveControl_LocalTrajectoryBegin(unsigned points);
BSP_CAN_Status_t FiveControl_LocalTrajectoryBeginProgram(unsigned points,const FiveTrajectory_Program *program);
void FiveControl_LocalTrajectoryStep(const FiveTrajectory_Point *points);
bool FiveControl_LocalTrajectoryOwned(void);
BSP_CAN_Status_t FiveControl_Drag(void); /* Select healthy manual idle; idempotent, no enable. */
/* Explicit remote native hold, healthy DRAG/G only; idempotent without
 * recapturing an existing center. Never cold-start/clear faults/enable. */
BSP_CAN_Status_t FiveControl_Impedance(void);
BSP_CAN_Status_t FiveControl_ImpedanceTest(unsigned joint,float offset_deg);
void FiveControl_Idle(void); /* Cancel active work to pure G; no enable, disable or fault clear. */
/* End external task ownership: cancel motion/hold into manual idle; preserve
 * existing DRAG or explicitly selected pure G. Never clear faults or enable. */
void FiveControl_Release(void);
BSP_CAN_Status_t FiveControl_KeyPress(void); /* Existing cold/exit, or cancel a local preset. */
BSP_CAN_Status_t FiveControl_Acknowledge(void); /* Explicit fault clear -> manual idle; no motion/enable. */
/* Explicit, supported legacy-J3 acquisition after a controller-only restart:
 * only J3 has never replied; the other four are fresh, enabled and stationary;
 * no gravity vector or fault other than missing feedback. Neutral -> one FC ->
 * fresh feedback -> existing gravity submission. Once per boot, no fault clear,
 * disable, reset, trajectory or automatic retry. */
BSP_CAN_Status_t FiveControl_ReadLegacyJ3(void);
/* Explicit one-shot warm recovery: same legacy acquisition/gates, followed by
 * one original ACK in the motor owner only AFTER fresh five-axis G submission.
 * No startup automation, other-axis enable, cold/reset, retry or old motion.
 * Idle/session release cancels the pending transaction; faults never auto-clear
 * outside this request. Old ReadLegacyJ3 remains acquisition-only. */
BSP_CAN_Status_t FiveControl_RecoverLegacyJ3(void);
/* Operator-confirmed *already disabled*, unloaded cold commissioning only.
 * This is not a live takeover. No reset, disable, fault clear or automatic retry. */
BSP_CAN_Status_t FiveControl_ColdStart(void);
#endif
