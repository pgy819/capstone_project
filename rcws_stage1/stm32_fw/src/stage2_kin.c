/**
 * stage2_kin.c — see stage2_kin.h. Port of stage2/rpi/s2_ik.py, s2_att.py, s2_ctrl.py (float).
 * Cost on the F401 (84 MHz, FPU): one warm-started S2_Pose ~ 10 trig calls per Newton step.
 */
#include "stage2_kin.h"

#include <math.h>
#include <stddef.h>

#define PI_F 3.14159265359f

/* leg i: (cos beta, sin beta), ball centre in the platform frame RP r + T_OFF t */
static const float k_c[3] = { 0.0f, -0.8660254038f, 0.8660254038f };     /* cos 90, 210, 330 */
static const float k_s[3] = { 1.0f, -0.5f, -0.5f };                       /* sin 90, 210, 330 */

static void ball(int i, float b[2])
{
    b[0] = S2_RP * k_c[i] - S2_T_OFF * k_s[i];
    b[1] = S2_RP * k_s[i] + S2_T_OFF * k_c[i];
}

/* R = Rz(yaw) Ry(pitch) Rx(roll) */
static void rot(float cr, float sr, float cp, float sp, float yaw, float R[3][3])
{
    const float cy = cosf(yaw), sy = sinf(yaw);
    R[0][0] = cy * cp; R[0][1] = cy * sp * sr - sy * cr; R[0][2] = cy * sp * cr + sy * sr;
    R[1][0] = sy * cp; R[1][1] = sy * sp * sr + cy * cr; R[1][2] = sy * sp * cr - cy * sr;
    R[2][0] = -sp;     R[2][1] = cp * sr;                R[2][2] = cp * cr;
}

static float wrap_pi(float a)
{
    while (a > PI_F)  { a -= 2.0f * PI_F; }
    while (a < -PI_F) { a += 2.0f * PI_F; }
    return a;
}

/* Crank angle reaching ball centre P (base frame), same branch as s2_kin.crank_angle. */
static int crank_angle(const float P[3], int i, float *alpha)
{
    const float u = P[0] * k_c[i] + P[1] * k_s[i] - S2_RB;
    const float w = P[2] - S2_HS;
    const float k = (u * u + w * w + S2_A * S2_A - S2_L * S2_L) / (2.0f * S2_A);
    const float rr = sqrtf(u * u + w * w);
    if (fabsf(k) > rr) {
        return -2;
    }
    const float ph = atan2f(w, u);
    const float d = acosf(k / rr);
    const float a1 = wrap_pi(ph - d), a2 = wrap_pi(ph + d);
    *alpha = (fabsf(a1) <= fabsf(a2)) ? a1 : a2;
    return 0;
}

int S2_Pose(float roll, float pitch, float dz, const float *guess, S2Pose_t *out)
{
    const float cr = cosf(roll), sr = sinf(roll), cp = cosf(pitch), sp = sinf(pitch);
    float x = 0.0f, y = 0.0f, yaw = 0.0f;
    float R[3][3];
    if (guess != NULL) {
        x = guess[0]; y = guess[1]; yaw = guess[2];
    }
    uint8_t it = 0u;
    for (;;) {
        rot(cr, sr, cp, sp, yaw, R);
        float f[3], J[3][3];
        float fmax = 0.0f;
        for (int i = 0; i < 3; i++) {
            float b[2];
            ball(i, b);
            const float r0 = R[0][0] * b[0] + R[0][1] * b[1];
            const float r1 = R[1][0] * b[0] + R[1][1] * b[1];
            /* (p0 + R b) . t - T_OFF, t = (-s, c, 0); d/dyaw of rows 0,1 = (-R1, R0) */
            f[i] = -k_s[i] * (x + r0) + k_c[i] * (y + r1) - S2_T_OFF;
            J[i][0] = -k_s[i];
            J[i][1] = k_c[i];
            J[i][2] = k_s[i] * r1 + k_c[i] * r0;
            if (fabsf(f[i]) > fmax) { fmax = fabsf(f[i]); }
        }
        if (fmax < 2e-5f) {
            break;
        }
        if (++it > 8u) {
            return -1;
        }
        const float det = J[0][0] * (J[1][1] * J[2][2] - J[1][2] * J[2][1])
                        - J[0][1] * (J[1][0] * J[2][2] - J[1][2] * J[2][0])
                        + J[0][2] * (J[1][0] * J[2][1] - J[1][1] * J[2][0]);
        if (fabsf(det) < 1e-9f) {
            return -1;
        }
        const float dx = (f[0] * (J[1][1] * J[2][2] - J[1][2] * J[2][1]) - J[0][1] * (f[1] * J[2][2] - J[1][2] * f[2])
                        + J[0][2] * (f[1] * J[2][1] - J[1][1] * f[2])) / det;
        const float dy = (J[0][0] * (f[1] * J[2][2] - J[1][2] * f[2]) - f[0] * (J[1][0] * J[2][2] - J[1][2] * J[2][0])
                        + J[0][2] * (J[1][0] * f[2] - f[1] * J[2][0])) / det;
        const float dq = (J[0][0] * (J[1][1] * f[2] - f[1] * J[2][1]) - J[0][1] * (J[1][0] * f[2] - f[1] * J[2][0])
                        + f[0] * (J[1][0] * J[2][1] - J[1][1] * J[2][0])) / det;
        x -= dx; y -= dy; yaw -= dq;
    }
    const float z = S2_HS + S2_L + dz;
    for (int i = 0; i < 3; i++) {
        float b[2], P[3];
        ball(i, b);
        P[0] = x + R[0][0] * b[0] + R[0][1] * b[1];
        P[1] = y + R[1][0] * b[0] + R[1][1] * b[1];
        P[2] = z + R[2][0] * b[0] + R[2][1] * b[1];
        if (crank_angle(P, i, &out->alpha[i]) != 0) {
            return -2;
        }
    }
    out->x = x; out->y = y; out->yaw = yaw; out->iters = it;
    return 0;
}

uint8_t S2_ClampTilt(float *roll, float *pitch, float tmax)
{
    const float m = sqrtf(*roll * *roll + *pitch * *pitch);
    if (m <= tmax) {
        return 0u;
    }
    const float k = tmax / m;
    *roll *= k;
    *pitch *= k;
    return 1u;
}

uint8_t S2_AlphaToSteps(const float *alpha, const int8_t *dir, uint16_t *steps)
{
    uint8_t clipped = 0u;
    for (int i = 0; i < 3; i++) {
        float ds = (float)dir[i] * alpha[i] * S2_STEPS_PER_RAD;
        if (ds > (float)S2_STEP_LIMIT)  { ds = (float)S2_STEP_LIMIT;  clipped = 1u; }
        if (ds < -(float)S2_STEP_LIMIT) { ds = -(float)S2_STEP_LIMIT; clipped = 1u; }
        steps[i] = (uint16_t)((float)S2_NEUTRAL + ds + 0.5f);   /* always > 0: round half up */
    }
    return clipped;
}

/* ---------------------------------------------------------------------------------------------- */
/* attitude                                                                                        */
/* ---------------------------------------------------------------------------------------------- */
void S2_QuatToR(const float q[4], float R[3][3])
{
    float n = sqrtf(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
    if (n < 1e-6f) { n = 1.0f; }
    const float w = q[0] / n, x = q[1] / n, y = q[2] / n, z = q[3] / n;
    R[0][0] = 1.0f - 2.0f * (y * y + z * z); R[0][1] = 2.0f * (x * y - w * z);        R[0][2] = 2.0f * (x * z + w * y);
    R[1][0] = 2.0f * (x * y + w * z);        R[1][1] = 1.0f - 2.0f * (x * x + z * z); R[1][2] = 2.0f * (y * z - w * x);
    R[2][0] = 2.0f * (x * z - w * y);        R[2][1] = 2.0f * (y * z + w * x);        R[2][2] = 1.0f - 2.0f * (x * x + y * y);
}

void S2_PlatformTilt(const S2Mount_t *m, const float q[4], float *roll, float *pitch)
{
    float R[3][3];
    S2_QuatToR(q, R);
    /* only row 2 of R_wp = R_ws R_sp is needed for roll/pitch */
    float r2[3];
    for (int j = 0; j < 3; j++) {
        r2[j] = R[2][0] * m->R[0][j] + R[2][1] * m->R[1][j] + R[2][2] * m->R[2][j];
    }
    float s = -r2[0];
    if (s > 1.0f) { s = 1.0f; }
    if (s < -1.0f) { s = -1.0f; }
    *roll = atan2f(r2[1], r2[2]);
    *pitch = asinf(s);
}

void S2_GyroToPlatform(const S2Mount_t *m, const float g_s[3], float g_p[3])
{
    for (int j = 0; j < 3; j++) {
        g_p[j] = m->R[0][j] * g_s[0] + m->R[1][j] * g_s[1] + m->R[2][j] * g_s[2];
    }
}

static void norm3(float v[3])
{
    const float n = sqrtf(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
    if (n > 1e-9f) { v[0] /= n; v[1] /= n; v[2] /= n; }
}

int S2_MountCalibrate(const float q_level[4], const float q_tilt[4], S2Mount_t *m, float *tilt_deg)
{
    /* Gravity only: the world "up" seen in the sensor frame at both poses. A turn about the vertical
       between the two captures (hand-held) does not move "up", so it cannot spoil the result.
       Platform +roll about +x lifts +y: "up" in the platform frame moves from +z toward +y, hence
       x_P = normalise(up_tilt x up_level). */
    float R1[3][3], R2[3][3];
    S2_QuatToR(q_level, R1);
    S2_QuatToR(q_tilt, R2);
    float zp[3] = { R1[2][0], R1[2][1], R1[2][2] };          /* R_ws^T e_z at the level pose */
    float u2[3] = { R2[2][0], R2[2][1], R2[2][2] };          /* ... at the tilted pose */
    norm3(zp);
    norm3(u2);
    float c = zp[0] * u2[0] + zp[1] * u2[1] + zp[2] * u2[2];
    if (c > 1.0f) { c = 1.0f; }
    if (c < -1.0f) { c = -1.0f; }
    *tilt_deg = acosf(c) * 57.2957795f;
    if (*tilt_deg < 5.0f) {
        return -1;
    }
    float xp[3] = { u2[1] * zp[2] - u2[2] * zp[1], u2[2] * zp[0] - u2[0] * zp[2], u2[0] * zp[1] - u2[1] * zp[0] };
    norm3(xp);                                               /* already perpendicular to zp */
    const float yp[3] = { zp[1] * xp[2] - zp[2] * xp[1], zp[2] * xp[0] - zp[0] * xp[2], zp[0] * xp[1] - zp[1] * xp[0] };
    for (int i = 0; i < 3; i++) {
        m->R[i][0] = xp[i];
        m->R[i][1] = yp[i];
        m->R[i][2] = zp[i];
    }
    return 0;
}

void S2_MountYaw(S2Mount_t *m, float yaw)
{
    const float c = cosf(yaw), sn = sinf(yaw);
    for (int i = 0; i < 3; i++) {
        const float x = m->R[i][0], y = m->R[i][1];
        m->R[i][0] = c * x + sn * y;
        m->R[i][1] = -sn * x + c * y;
    }
}

void S2_MountTrim(S2Mount_t *m, float droll, float dpitch)
{
    /* new platform axes = old axes turned by Rx(-droll) Ry(-dpitch): the frame the leveller zeroes
       is tipped the other way, so the platform ends up tipped by +droll / +dpitch */
    const float cr = cosf(-droll), sr = sinf(-droll), cp = cosf(-dpitch), sp = sinf(-dpitch);
    const float T[3][3] = { { cp, 0.0f, sp },
                            { sr * sp, cr, -sr * cp },
                            { -cr * sp, sr, cr * cp } };       /* Rx(-droll) * Ry(-dpitch) */
    for (int i = 0; i < 3; i++) {
        const float a0 = m->R[i][0], a1 = m->R[i][1], a2 = m->R[i][2];
        for (int j = 0; j < 3; j++) {
            m->R[i][j] = a0 * T[0][j] + a1 * T[1][j] + a2 * T[2][j];
        }
    }
}

uint8_t S2_MountValid(const S2Mount_t *m, float tol)
{
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
            const float d = m->R[0][i] * m->R[0][j] + m->R[1][i] * m->R[1][j] + m->R[2][i] * m->R[2][j];
            const float e = d - ((i == j) ? 1.0f : 0.0f);
            if (!(fabsf(e) <= tol)) {                          /* also rejects NaN */
                return 0u;
            }
        }
    }
    return 1u;
}

void S2_QuatAccReset(S2QuatAcc_t *a)
{
    for (int i = 0; i < 4; i++) { a->sum[i] = 0.0f; a->ref[i] = 0.0f; }
    a->n = 0u;
}

void S2_QuatAccAdd(S2QuatAcc_t *a, const float q[4])
{
    if (a->n == 0u) {
        for (int i = 0; i < 4; i++) { a->ref[i] = q[i]; }
    }
    const float d = q[0] * a->ref[0] + q[1] * a->ref[1] + q[2] * a->ref[2] + q[3] * a->ref[3];
    const float s = (d >= 0.0f) ? 1.0f : -1.0f;
    for (int i = 0; i < 4; i++) { a->sum[i] += s * q[i]; }
    a->n++;
}

int S2_QuatAccMean(const S2QuatAcc_t *a, float q[4])
{
    if (a->n == 0u) {
        return -1;
    }
    const float n = sqrtf(a->sum[0] * a->sum[0] + a->sum[1] * a->sum[1] + a->sum[2] * a->sum[2] + a->sum[3] * a->sum[3]);
    if (n < 1e-9f) {
        return -1;
    }
    for (int i = 0; i < 4; i++) { q[i] = a->sum[i] / n; }
    return 0;
}

/* ---------------------------------------------------------------------------------------------- */
/* leveller                                                                                        */
/* ---------------------------------------------------------------------------------------------- */
static float deadband(float e, float db)
{
    if (e > db)  { return e - db; }
    if (e < -db) { return e + db; }
    return 0.0f;
}

void S2_CtrlReset(S2Ctrl_t *c)
{
    c->u[0] = c->u[1] = 0.0f;
    c->primed = 0u;
    c->saturated = 0u;
}

void S2_CtrlHold(S2Ctrl_t *c)
{
    c->primed = 0u;
}

void S2_CtrlStep(S2Ctrl_t *c, const S2CtrlCfg_t *cfg, const float tilt[2], const float w[2], float dt)
{
    float e[2], cand[2];
    for (int i = 0; i < 2; i++) {
        e[i] = deadband(-tilt[i], cfg->deadband);
    }
    if (!c->primed) {
        for (int i = 0; i < 2; i++) { c->e_prev[i] = e[i]; c->w_prev[i] = w[i]; }
        c->primed = 1u;
    }
    for (int i = 0; i < 2; i++) {
        cand[i] = c->u[i] + cfg->kp * (e[i] - c->e_prev[i]) + cfg->ki * e[i] * dt - cfg->kd * (w[i] - c->w_prev[i]);
    }
    c->saturated = S2_ClampTilt(&cand[0], &cand[1], cfg->umax);
    const float lim = cfg->rate * dt;
    for (int i = 0; i < 2; i++) {
        float du = cand[i] - c->u[i];
        if (du > lim)  { du = lim; }
        if (du < -lim) { du = -lim; }
        c->u[i] += du;
        c->e_prev[i] = e[i];
        c->w_prev[i] = w[i];
    }
}
