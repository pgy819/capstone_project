/**
 * servo_guard.h — motion shaping and safety supervisor for the 500 Hz servo loop (scenarios I, J)
 *
 *  Motion shaping (per axis, all in servo steps, 4096 steps = 360 deg, 1 tick = 2 ms):
 *    - deadband on the vision pixel error (no hunting around the centre)
 *    - velocity limit and acceleration limit on the goal; a harder deceleration when braking
 *    - goal clamped to the EEPROM soft limits; at a limit the velocity is zeroed (anti-windup:
 *      the goal no longer runs away beyond the point where the servo has stopped)
 *
 *  Safety supervisor (one state for both axes):
 *    RUN        vision packets fresh and target valid             -> follow
 *    HOLD       target lost / coasting too long / comm gap > 0.5 s  -> brake to a stop, hold the goal
 *    TORQUE_OFF comm gap > 10 s (Pi gone)                          -> torque off, servos go limp
 *    RAMP       packets back after TORQUE_OFF                      -> torque on at a low speed for 1 s
 *    ESTOP      B1 pressed (latched until reset) or software ESTOP  -> torque off, nothing else
 *               (a software ESTOP can be released: Guard_ClearEstop -> TORQUE_OFF -> RAMP)
 *
 * Pure C, no HAL: build with -DRCWS_HOST_TEST for the host tests (tests/test_guard.c).
 */
#ifndef SERVO_GUARD_H
#define SERVO_GUARD_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define GUARD_STEPS_PER_DEG   (4096.0f / 360.0f)
#define GUARD_TICK_S          0.002f

typedef struct {
    float pos_min, pos_max;   /* goal clamp [steps] = EEPROM angle limits */
    float v_max;              /* [steps/tick] */
    float a_max;              /* [steps/tick^2] while following */
    float a_brake;            /* [steps/tick^2] while braking to a stop */
} AxisLimits_t;

typedef struct {
    float goal;               /* [steps] */
    float v;                  /* [steps/tick] */
} AxisState_t;

/** Limits from physical units (deg, deg/s, deg/s^2). */
AxisLimits_t Guard_Limits(float pos_min, float pos_max, float v_max_dps, float a_max_dps2, float a_brake_dps2);

/** Pixel error with a deadband: 0 inside +-db, shifted outside (no step at the edge). */
float Guard_Deadband(float e, float db);

/**
 * Deadband with start/stop hysteresis, per axis (adapted from the team's wheel-mode "start at 100 %,
 * stop at 65 %" rule for our position-mode incremental PD):
 *  - HOLD -> MOVE as soon as one camera frame has |e| > db (no extra delay on a real move).
 *  - MOVE -> HOLD only after `dwell` consecutive frames with |e| <= stop_ratio * db
 *    (one noisy frame does not stop the axis, one noisy frame does not start it).
 *  - While moving the output is the soft deadband around stop_ratio * db, so the axis settles closer
 *    to the centre than db instead of parking on the db edge and chattering there.
 * State changes only on a new camera frame (new_frame = 1); between frames the 500 Hz ticks reuse it.
 * Returns the shaped error; *moving tells the caller whether the axis may move at all (P and D).
 */
typedef struct {
    uint8_t moving;           /* 0 = HOLD, 1 = MOVE */
    uint8_t below;            /* consecutive frames under the stop threshold */
} DbHyst_t;

/**
 * Oscillation guard, per axis (field 2026-12-08: a phone at 15-20 cm made the gimbal swing hard enough
 * to fear for the camera cable). Watches the commanded goal: when it reverses direction
 * OSC_TRIP_N times within quiet gaps of < OSC_QUIET_TICKS, each swing at least OSC_SWING_MIN_STEPS,
 * it brakes the axis for OSC_HOLD_TICKS and cuts that axis' gain to OSC_SCALE_TRIP, which then
 * recovers to 1 over about 6 s. Independent of the Pi: works even with wrong gains from the web.
 * Call once per tick while following; returns 1 while braking (command zero velocity).
 */
#define OSC_SWING_MIN_STEPS  34.0f    /* 3 deg */
#define OSC_VEL_EPS          0.05f    /* steps/tick (~2 deg/s): below = not moving */
#define OSC_QUIET_TICKS      400u     /* 0.8 s without a reversal: count restarts */
#define OSC_TRIP_N           4u       /* reversals = two full swings */
#define OSC_HOLD_TICKS       250u     /* 0.5 s braking */
#define OSC_SCALE_TRIP       0.4f
#define OSC_SCALE_RECOVER    0.0002f  /* per tick: 0.4 -> 1 in 3000 ticks (6 s) */
typedef struct {
    float    ext;          /* goal at the last reversal [steps] */
    int8_t   dir;          /* -1 / 0 / +1 */
    uint8_t  n;            /* reversals counted */
    uint16_t quiet;        /* ticks since the last counted reversal */
    uint16_t hold;         /* braking ticks left */
    float    scale;        /* gain multiplier, 1 = normal */
    uint32_t trips;
} OscGuard_t;
void    Guard_OscInit(OscGuard_t *o);
void    Guard_OscReset(OscGuard_t *o);   /* not following (jog, hold, ...): forget the swing count */
uint8_t Guard_OscStep(OscGuard_t *o, float goal, float v_cmd);

float Guard_DeadbandHyst(DbHyst_t *h, float e, float db, float stop_ratio, uint8_t dwell, uint8_t new_frame);
static inline void Guard_DeadbandHystReset(DbHyst_t *h) { h->moving = 0u; h->below = 0u; }

/**
 * One tick of motion shaping. v_cmd is the requested goal velocity [steps/tick] (the PD increment);
 * braking = 1 ignores v_cmd and decelerates to zero at a_brake. Returns the new goal.
 */
float Guard_AxisStep(AxisState_t *s, const AxisLimits_t *l, float v_cmd, uint8_t braking);

typedef enum {
    GUARD_RUN = 0,
    GUARD_HOLD,
    GUARD_TORQUE_OFF,
    GUARD_RAMP,
    GUARD_ESTOP
} GuardState_t;

typedef struct {
    uint32_t hold_ticks;      /* comm gap -> HOLD           (250  = 0.5 s) */
    uint32_t off_ticks;       /* comm gap -> TORQUE_OFF     (5000 = 10 s)  */
    uint32_t ramp_ticks;      /* RAMP duration              (500  = 1 s)   */
} GuardCfg_t;

typedef struct {
    GuardState_t state;
    uint32_t ramp_left;
    uint8_t  torque_on;       /* torque wanted in this state */
    uint32_t ticks_in_state;  /* for periodic resends of the torque packet */
} Guard_t;

void Guard_Init(Guard_t *g);

/**
 * Advance the supervisor by one tick.
 *   comm_gap_ticks : ticks since the last valid packet
 *   target_valid   : last packet says DETECTED / COASTING (aim output FOLLOW / PREDICT)
 *   estop          : emergency stop latched (B1)
 * Returns the new state; g->torque_on tells whether the servos must be held or limp. The caller
 * sends the torque packet itself (periodically while limp, at the start of RAMP), because a DMA
 * frame can be skipped when the bus is busy.
 */
GuardState_t Guard_Update(Guard_t *g, const GuardCfg_t *c, uint32_t comm_gap_ticks, uint8_t target_valid, uint8_t estop);

/** Release a latched ESTOP (software ESTOP only: the caller keeps B1 latched). The supervisor goes to
 *  TORQUE_OFF and comes back through RAMP (slow) on the next fresh packet. Must not be called while the
 *  estop input is still asserted. */
void Guard_ClearEstop(Guard_t *g);

const char *Guard_Name(GuardState_t s);

#ifdef __cplusplus
}
#endif

#endif /* SERVO_GUARD_H */
