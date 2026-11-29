/**
 * stage2_kin.h — Stage 2 (3-RRS levelling platform) math: inverse kinematics, IMU mount, leveller.
 *
 * Pure C, float, no HAL, no dynamic memory: runs inside TIM2_IRQHandler (500 Hz) and builds on the
 * host with -DRCWS_HOST_TEST (host_test/test_stage2.c, golden values from s2_kin.py).
 *
 * Mechanism v0.8e (claude/STAGE2_MECH.md, s2_kin.Geo, unchanged since v0.1), mm / rad:
 *   base origin = base plate top centre, z up; leg i at azimuth 90 + 120 i deg (ID 3, 4, 5)
 *   platform rotation rot(roll, pitch, yaw) = Rz Ry Rx (roll about x = handle axis, pitch about y)
 *   crank alpha: horizontal outward = 0, > 0 = tip up; neutral = 2048 steps
 * Parasitic x, y, yaw (each ball held in its leg plane) are solved by Newton on an analytic 3x3
 * Jacobian, warm-started from the previous tick (1-2 iterations at 500 Hz).
 */
#ifndef STAGE2_KIN_H
#define STAGE2_KIN_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* geometry (s2_kin.Geo) */
#define S2_RB           35.0f
#define S2_HS           34.0f
#define S2_A            35.0f
#define S2_L            60.0f
#define S2_RP           70.0f
#define S2_T_OFF        12.7f
#define S2_BETA0_DEG    90.0f

/* servos */
#define S2_NEUTRAL          2048
#define S2_STEPS_PER_RAD    (4096.0f / 6.28318530718f)
#define S2_STEP_LIMIT       592          /* crank +-52 deg = platform +-20 deg */
#define S2_TILT_MAX_RAD     0.34906585f  /* 20 deg: design envelope (disc) */

typedef struct {
    float alpha[3];     /* crank angles [rad], legs ID3, ID4, ID5 */
    float x, y, yaw;    /* parasitic motion [mm, mm, rad] (yaw -> Pan) */
    uint8_t iters;
} S2Pose_t;

/** IK. guess = previous (x, y, yaw) or NULL. Returns 0 on success, -1 (no convergence), -2 (out of reach). */
int S2_Pose(float roll, float pitch, float dz, const float *guess, S2Pose_t *out);

/** Scale (roll, pitch) onto the disc |.| <= tmax. Returns 1 if clamped. */
uint8_t S2_ClampTilt(float *roll, float *pitch, float tmax);

/** Crank angles -> goal positions (NEUTRAL + dir * alpha * steps/rad, clipped to +-STEP_LIMIT). Returns 1 if clipped. */
uint8_t S2_AlphaToSteps(const float *alpha, const int8_t *dir, uint16_t *steps);

/* ---------------------------------------------------------------------------------------------- */
/* IMU mount (BNO085 board is upside down under the platform)                                      */
/*   R_ws: sensor in world (Game Rotation Vector), R_sp: platform axes in the sensor frame (columns) */
/*   R_wp = R_ws R_sp -> roll/pitch; gyro_p = R_sp^T gyro_s. No Euler offsets -> no +-180 deg wrap.  */
/* ---------------------------------------------------------------------------------------------- */
typedef struct {
    float R[3][3];      /* R_sp */
} S2Mount_t;

void  S2_QuatToR(const float q[4], float R[3][3]);                       /* q = (w, x, y, z) */
void  S2_PlatformTilt(const S2Mount_t *m, const float q[4], float *roll, float *pitch);
void  S2_GyroToPlatform(const S2Mount_t *m, const float g_s[3], float g_p[3]);

/**
 * Calibration: q_level = mean quaternion with the base on a level table (platform level, servos at
 * neutral); q_tilt = mean quaternion with the ID3 side (+y) lifted by >= 5 deg about the handle axis.
 * Uses the gravity direction of both poses only, so a turn about the vertical in between (hand-held)
 * is ignored. Returns 0 ok, -1 tilt too small (< 5 deg). *tilt_deg = measured tilt of step 2.
 */
int S2_MountCalibrate(const float q_level[4], const float q_tilt[4], S2Mount_t *m, float *tilt_deg);

/** 1 if R is orthonormal within tol (guards a flash record). */
uint8_t S2_MountValid(const S2Mount_t *m, float tol);
/* rotate the platform x/y axes by yaw [rad] about the platform z (trims a mis-aimed 'cal tilt':
   tilt components become Rot(-yaw) of the old ones) */
void S2_MountYaw(S2Mount_t *m, float yaw);
/* tilt the platform reference: afterwards the leveller holds the platform turned by +droll about x
   and +dpitch about y relative to where it held it before [rad] */
void S2_MountTrim(S2Mount_t *m, float droll, float dpitch);

/** Accumulate sign-aligned quaternions; mean = normalised sum. */
typedef struct {
    float sum[4];
    float ref[4];
    uint32_t n;
} S2QuatAcc_t;
void S2_QuatAccReset(S2QuatAcc_t *a);
void S2_QuatAccAdd(S2QuatAcc_t *a, const float q[4]);
int  S2_QuatAccMean(const S2QuatAcc_t *a, float q[4]);   /* -1 if empty */

/* ---------------------------------------------------------------------------------------------- */
/* Leveller: incremental PI + gyro D (reference control law)                                       */
/*   e = deadband(-tilt); du = Kp (e - e_prev) + Ki e dt - Kd (w - w_prev)                           */
/*   u = platform attitude relative to the base; projected onto the 20 deg disc every tick (in the  */
/*   velocity form u is the integrator, so projection is the anti-windup); slew limited.            */
/* ---------------------------------------------------------------------------------------------- */
typedef struct {
    float kp, ki, kd;
    float deadband;     /* rad */
    float umax;         /* rad */
    float rate;         /* rad/s */
} S2CtrlCfg_t;

typedef struct {
    float u[2];
    float e_prev[2];
    float w_prev[2];
    uint8_t primed;     /* 0 -> no difference terms on the next step */
    uint8_t saturated;
} S2Ctrl_t;

void S2_CtrlReset(S2Ctrl_t *c);
void S2_CtrlHold(S2Ctrl_t *c);                       /* stale IMU: keep u, forget the differences */
void S2_CtrlStep(S2Ctrl_t *c, const S2CtrlCfg_t *cfg, const float tilt[2], const float w[2], float dt);

#ifdef __cplusplus
}
#endif

#endif /* STAGE2_KIN_H */
