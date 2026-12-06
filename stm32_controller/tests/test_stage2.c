/*
 * Host tests for Stage 2 math (stage2_kin.c) and the generic STS builders/parser.
 *   cc -std=c99 -O2 -Wall -Wextra -DRCWS_HOST_TEST -I../include test_stage2.c ../src/stage2_kin.c ../src/feetech_sts.c ../src/bno085.c -lm -o test_stage2 && ./test_stage2
 * Golden IK values: s2_golden.h, generated from mechanical/generators/s2_kin.py (Stage 2 v0.8 kinematics, unchanged since v0.1) (scipy fsolve).
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "bno085.h"
#include "feetech_sts.h"
#include "stage2_kin.h"
#include "s2_golden.h"

static int fails = 0;
#define CHECK(c) do { if (!(c)) { printf("  FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); fails++; } } while (0)
#define DEG(x) ((x) * 57.29577951)

static void rotd(double r, double p, double y, double R[3][3])
{
    const double cr = cos(r), sr = sin(r), cp = cos(p), sp = sin(p), cy = cos(y), sy = sin(y);
    R[0][0] = cy * cp; R[0][1] = cy * sp * sr - sy * cr; R[0][2] = cy * sp * cr + sy * sr;
    R[1][0] = sy * cp; R[1][1] = sy * sp * sr + cy * cr; R[1][2] = sy * sp * cr - cy * sr;
    R[2][0] = -sp;     R[2][1] = cp * sr;                R[2][2] = cp * cr;
}

static void matmul(double A[3][3], double B[3][3], double C[3][3])
{
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++)
            C[i][j] = A[i][0] * B[0][j] + A[i][1] * B[1][j] + A[i][2] * B[2][j];
}

static void R_to_quat(double R[3][3], float q[4])
{
    const double tr = R[0][0] + R[1][1] + R[2][2];
    double w, x, y, z;
    if (tr > 0) {
        const double s = sqrt(tr + 1.0) * 2;
        w = 0.25 * s; x = (R[2][1] - R[1][2]) / s; y = (R[0][2] - R[2][0]) / s; z = (R[1][0] - R[0][1]) / s;
    } else if (R[0][0] > R[1][1] && R[0][0] > R[2][2]) {
        const double s = sqrt(1.0 + R[0][0] - R[1][1] - R[2][2]) * 2;
        w = (R[2][1] - R[1][2]) / s; x = 0.25 * s; y = (R[0][1] + R[1][0]) / s; z = (R[0][2] + R[2][0]) / s;
    } else if (R[1][1] > R[2][2]) {
        const double s = sqrt(1.0 + R[1][1] - R[0][0] - R[2][2]) * 2;
        w = (R[0][2] - R[2][0]) / s; x = (R[0][1] + R[1][0]) / s; y = 0.25 * s; z = (R[1][2] + R[2][1]) / s;
    } else {
        const double s = sqrt(1.0 + R[2][2] - R[0][0] - R[1][1]) * 2;
        w = (R[1][0] - R[0][1]) / s; x = (R[0][2] + R[2][0]) / s; y = (R[1][2] + R[2][1]) / s; z = 0.25 * s;
    }
    q[0] = (float)w; q[1] = (float)x; q[2] = (float)y; q[3] = (float)z;
}

static void test_ik_golden(void)
{
    const size_t n = sizeof(k_golden) / sizeof(k_golden[0]);
    double worst = 0, worst_yaw = 0;
    int max_it_warm = 0;
    float guess[3] = { 0, 0, 0 };
    for (size_t k = 0; k < n; k++) {
        const double *g = k_golden[k];
        S2Pose_t p;
        CHECK(S2_Pose((float)g[0], (float)g[1], (float)g[2], NULL, &p) == 0);
        for (int i = 0; i < 3; i++) {
            const double e = fabs(p.alpha[i] - g[3 + i]);
            if (e > worst) worst = e;
        }
        if (fabs(p.yaw - g[6]) > worst_yaw) worst_yaw = fabs(p.yaw - g[6]);
    }
    /* warm start along a smooth hand-tilt trajectory (500 Hz) */
    for (int t = 0; t < 2000; t++) {
        S2Pose_t p;
        const float r = 0.30f * sinf(t * 0.004f), q = 0.20f * cosf(t * 0.0023f);
        CHECK(S2_Pose(r, q, 0.0f, guess, &p) == 0);
        guess[0] = p.x; guess[1] = p.y; guess[2] = p.yaw;
        if (t > 0 && p.iters > max_it_warm) max_it_warm = p.iters;
    }
    printf("  IK vs s2_kin: %u poses, max crank error %.5f deg, max yaw error %.5f deg, warm iters <= %d\n",
           (unsigned)n, DEG(worst), DEG(worst_yaw), max_it_warm);
    CHECK(DEG(worst) < 0.05);
    CHECK(DEG(worst_yaw) < 0.01);
    CHECK(max_it_warm <= 2);
}

static void test_ik_sign_and_steps(void)
{
    S2Pose_t p;
    CHECK(S2_Pose(0.0873f, 0.0f, 0.0f, NULL, &p) == 0);     /* +5 deg roll lifts +y = ID3 */
    CHECK(p.alpha[0] > 0 && p.alpha[1] < 0 && p.alpha[2] < 0);
    const int8_t dir[3] = { 1, 1, -1 };
    const float a[3] = { 0.0f, 0.1745329f, 1.2f };
    uint16_t s[3];
    CHECK(S2_AlphaToSteps(a, dir, s) == 1);
    CHECK(s[0] == 2048 && s[1] == 2048 + 114 && s[2] == 2048 - 592);
    float r = 0.6f, q = 0.8f;
    CHECK(S2_ClampTilt(&r, &q, S2_TILT_MAX_RAD) == 1 && fabsf(sqrtf(r * r + q * q) - S2_TILT_MAX_RAD) < 1e-6f);
}

static void test_mount(void)
{
    srand(7);
    for (int trial = 0; trial < 50; trial++) {
        /* upside-down chip, unknown yaw, a few degrees of mounting error */
        double M1[3][3], M2[3][3], Rsp[3][3], Rps[3][3];
        rotd(3.14159265358979, 0, (rand() / (double)RAND_MAX - 0.5) * 6.28, M1);
        rotd((rand() / (double)RAND_MAX - 0.5) * 0.14, (rand() / (double)RAND_MAX - 0.5) * 0.14, 0, M2);
        matmul(M1, M2, Rsp);
        for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) Rps[i][j] = Rsp[j][i];
        const double yaw0 = (rand() / (double)RAND_MAX - 0.5) * 6.0;
        double W[3][3], S[3][3];
        float q1[4], q2[4], tilt_deg;
        rotd(0, 0, yaw0, W); matmul(W, Rps, S); R_to_quat(S, q1);
        /* +12 deg roll, and the hand also turned it about the vertical by up to +-30 deg in between */
        rotd(0.2094, 0, yaw0 + (rand() / (double)RAND_MAX - 0.5) * 1.05, W); matmul(W, Rps, S); R_to_quat(S, q2);
        S2Mount_t m;
        CHECK(S2_MountCalibrate(q1, q2, &m, &tilt_deg) == 0);
        CHECK(fabsf(tilt_deg - 12.0f) < 0.05f);
        double err = 0;
        for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) err = fmax(err, fabs(m.R[i][j] - Rsp[i][j]));
        CHECK(err < 1e-4);
        CHECK(S2_MountValid(&m, 1e-3f));
        /* live tilt: no wrap although the raw chip roll is near +-180 deg */
        const double rp[3][2] = { { 0, 0 }, { 0.2, -0.1 }, { -0.3, 0.25 } };
        for (int k = 0; k < 3; k++) {
            float q[4], r, p;
            rotd(rp[k][0], rp[k][1], yaw0 + 1.0, W); matmul(W, Rps, S); R_to_quat(S, q);
            S2_PlatformTilt(&m, q, &r, &p);
            CHECK(fabs(r - rp[k][0]) < 2e-4 && fabs(p - rp[k][1]) < 2e-4);
        }
        /* gyro: v_s = R_sp v_p */
        const float wp[3] = { 0.3f, -0.2f, 0.1f };
        float ws[3], back[3];
        for (int i = 0; i < 3; i++) ws[i] = (float)(Rsp[i][0] * wp[0] + Rsp[i][1] * wp[1] + Rsp[i][2] * wp[2]);
        S2_GyroToPlatform(&m, ws, back);
        CHECK(fabsf(back[0] - wp[0]) < 1e-4f && fabsf(back[1] - wp[1]) < 1e-4f && fabsf(back[2] - wp[2]) < 1e-4f);
    }
    /* rejected calibrations */
    {
        double W[3][3], S[3][3], Rps[3][3];
        float q1[4], q2[4], t;
        S2Mount_t m;
        rotd(3.14159265358979, 0, 0, Rps);
        R_to_quat(Rps, q1);
        rotd(0.035, 0, 0, W); matmul(W, Rps, S); R_to_quat(S, q2);
        CHECK(S2_MountCalibrate(q1, q2, &m, &t) == -1);                    /* 2 deg only */
        rotd(0, 0, 0.26, W); matmul(W, Rps, S); R_to_quat(S, q2);
        CHECK(S2_MountCalibrate(q1, q2, &m, &t) == -1);                    /* yaw only: no tilt at all */
    }
    /* quaternion mean with sign flips */
    S2QuatAcc_t a;
    S2_QuatAccReset(&a);
    const float qa[4] = { 0.1f, 0.99f, 0.05f, 0.0f }, qb[4] = { -0.1f, -0.99f, -0.05f, 0.0f };
    S2_QuatAccAdd(&a, qa); S2_QuatAccAdd(&a, qb);
    float qm[4];
    CHECK(S2_QuatAccMean(&a, qm) == 0 && qm[1] > 0.98f);
}

static void test_ctrl(void)
{
    const S2CtrlCfg_t cfg = { 0.76f, 32.0f, 0.008f, 0.0017453f, S2_TILT_MAX_RAD, 2.094f };
    S2Ctrl_t c;
    S2_CtrlReset(&c);
    const float w0[2] = { 0, 0 };
    float tilt[2] = { 0.0524f, 0.0f };
    for (int k = 0; k < 10; k++) S2_CtrlStep(&c, &cfg, tilt, w0, 0.002f);
    CHECK(c.u[0] < 0.0f && c.u[1] == 0.0f);                                /* +roll -> negative command */
    /* saturation at the disc edge, then immediate release (no wound-up integral) */
    const S2CtrlCfg_t fast = { 0.76f, 32.0f, 0.008f, 0.0017453f, S2_TILT_MAX_RAD, 1e6f };
    S2_CtrlReset(&c);
    tilt[0] = 0.0873f; tilt[1] = 0.0873f;
    for (int k = 0; k < 15000; k++) S2_CtrlStep(&c, &fast, tilt, w0, 0.002f);
    const float m0 = sqrtf(c.u[0] * c.u[0] + c.u[1] * c.u[1]);
    CHECK(fabsf(m0 - S2_TILT_MAX_RAD) < 1e-5f && c.saturated);
    tilt[0] = tilt[1] = -0.0087f;
    S2_CtrlStep(&c, &fast, tilt, w0, 0.002f);
    const float m1 = sqrtf(c.u[0] * c.u[0] + c.u[1] * c.u[1]);
    S2_CtrlStep(&c, &fast, tilt, w0, 0.002f);
    const float m2 = sqrtf(c.u[0] * c.u[0] + c.u[1] * c.u[1]);
    CHECK(m2 < m1 && m1 < m0 - 0.0175f);
    /* slew limit 120 deg/s -> 0.24 deg per 2 ms tick */
    const S2CtrlCfg_t stiff = { 100.0f, 0.0f, 0.0f, 0.0f, S2_TILT_MAX_RAD, 2.094f };
    S2_CtrlReset(&c);
    tilt[0] = tilt[1] = 0.0f;
    S2_CtrlStep(&c, &stiff, tilt, w0, 0.002f);
    tilt[0] = 0.17f;
    S2_CtrlStep(&c, &stiff, tilt, w0, 0.002f);
    CHECK(fabsf(c.u[0]) <= 2.094f * 0.002f + 1e-7f);
}

/* closed loop: base disturbance -> platform (servo lag) -> mount -> controller -> IK */
static void test_closed_loop(void)
{
    const S2CtrlCfg_t cfg = { 0.76f, 32.0f, 0.008f, 0.0017453f, S2_TILT_MAX_RAD, 2.094f };
    S2Ctrl_t c;
    S2_CtrlReset(&c);
    double M[3][3], Rps[3][3], Rsp[3][3];
    rotd(3.14159265358979, 0.03, 0.7, M);
    for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) { Rsp[i][j] = M[i][j]; Rps[i][j] = M[j][i]; }
    S2Mount_t m;
    for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) m.R[i][j] = (float)Rsp[i][j];
    double ur = 0, up = 0;                 /* actual platform attitude relative to the base */
    const double dt = 0.002, tau = 0.02;
    double worst_late = 0;
    float guess[3] = { 0, 0, 0 };
    for (int k = 0; k < 2000; k++) {       /* 4 s, 8 / -5 deg step at 0.2 s */
        const double t = k * dt;
        double Rb[3][3], Ru[3][3], Rwp[3][3], Rws[3][3];
        rotd(t > 0.2 ? 0.1396 : 0, t > 0.2 ? -0.0873 : 0, 0.3, Rb);
        rotd(ur, up, 0, Ru);
        matmul(Rb, Ru, Rwp);
        matmul(Rwp, Rps, Rws);
        float q[4], tilt[2];
        R_to_quat(Rws, q);
        S2_PlatformTilt(&m, q, &tilt[0], &tilt[1]);
        const float w[2] = { 0, 0 };
        S2_CtrlStep(&c, &cfg, tilt, w, (float)dt);
        S2Pose_t p;
        CHECK(S2_Pose(c.u[0], c.u[1], 0.0f, guess, &p) == 0);
        guess[0] = p.x; guess[1] = p.y; guess[2] = p.yaw;
        ur += (c.u[0] - ur) * dt / tau;    /* first-order servo lag on the attitude */
        up += (c.u[1] - up) * dt / tau;
        if (t > 2.5) {
            double a[3][3], rr;
            rotd(ur, up, 0, Ru); matmul(Rb, Ru, a);
            rr = sqrt(pow(atan2(a[2][1], a[2][2]), 2) + pow(asin(-a[2][0]), 2));
            if (rr > worst_late) worst_late = rr;
        }
    }
    printf("  closed loop: residual tilt after a 8/-5 deg base step = %.3f deg (deadband 0.1 deg/axis)\n", DEG(worst_late));
    CHECK(DEG(worst_late) < 0.3);
}

static void test_sts_generic(void)
{
    /* N-servo builder with n = 2 must equal the Stage 1 builder */
    uint8_t a[64], b[64];
    const uint8_t ids2[2] = { STS_PAN_ID, STS_TILT_ID };
    const uint16_t pos2[2] = { 2100, 1990 }, spd2[2] = { 3400, 300 };
    CHECK(STS_BuildSyncPosSpeedN(a, ids2, pos2, spd2, 2) == STS_SYNC_WRITE_LEN);
    STS_BuildSyncWritePosSpeed(b, 2100, 3400, 1990, 300);
    CHECK(memcmp(a, b, STS_SYNC_WRITE_LEN) == 0);
    const uint8_t en2[2] = { 1, 1 };
    CHECK(STS_BuildSyncByteN(a, STS_ADDR_TORQUE_ENABLE, ids2, en2, 2) == STS_SYNC_TORQUE_LEN);
    STS_BuildSyncTorque(b, 1);
    CHECK(memcmp(a, b, STS_SYNC_TORQUE_LEN) == 0);
    /* 5 servos = 43 B, as budgeted */
    const uint8_t ids5[5] = { 2, 1, 3, 4, 5 };
    const uint16_t pos5[5] = { 2048, 2048, 2256, 1806, 2079 }, spd5[5] = { 3400, 3400, 3400, 3400, 3400 };
    CHECK(STS_BuildSyncPosSpeedN(a, ids5, pos5, spd5, 5) == 43 && a[3] == 39);
    /* read builder matches the Stage 1 position read */
    STS_BuildRead(a, 4, STS_ADDR_PRESENT_POS, 2);
    STS_BuildReadPos(b, 4);
    CHECK(memcmp(a, b, 8) == 0);
    /* parser: echo + noise + reply (10-byte status block) */
    uint8_t rx[64];
    uint32_t n = 0;
    rx[n++] = 0x13;
    STS_BuildRead(&rx[n], 4, STS_ADDR_STATUS_BLOCK, 10); n += 8;
    const uint8_t prm[10] = { 0x00, 0x08, 0x05, 0x80, 0x2C, 0x05, 120, 41, 0, 0 };
    uint8_t *f = &rx[n];
    f[0] = 0xFF; f[1] = 0xFF; f[2] = 4; f[3] = 12; f[4] = 0x20;
    memcpy(&f[5], prm, 10);
    uint32_t s = 0;
    for (int i = 2; i < 15; i++) s += f[i];
    f[15] = (uint8_t)(~s & 0xFF);
    n += 16;
    uint8_t out[10], err = 0;
    CHECK(STS_ParseReadReply(rx, n, 4, STS_ADDR_STATUS_BLOCK, 10, out, &err) == 1 && memcmp(out, prm, 10) == 0 && err == 0x20);
    CHECK(STS_ParseReadReply(rx, n, 5, STS_ADDR_STATUS_BLOCK, 10, out, &err) == 0);
    f[15] ^= 0xFF;
    CHECK(STS_ParseReadReply(rx, n, 4, STS_ADDR_STATUS_BLOCK, 10, out, &err) == 0);
    /* 2-byte read: the echoed request has the same length and must be skipped */
    n = 0;
    STS_BuildRead(&rx[n], 3, STS_ADDR_PRESENT_POS, 2); n += 8;
    f = &rx[n];
    f[0] = 0xFF; f[1] = 0xFF; f[2] = 3; f[3] = 4; f[4] = 0; f[5] = 0x10; f[6] = 0x08;
    f[7] = (uint8_t)(~(3 + 4 + 0 + 0x10 + 0x08) & 0xFF);
    n += 8;
    CHECK(STS_ParseReadReply(rx, n, 3, STS_ADDR_PRESENT_POS, 2, out, &err) == 1 && out[0] == 0x10 && out[1] == 0x08);
}

static void test_bno_parse(void)
{
    /* channel 3 packet as returned by the second (full) read: continuation bit set in the header */
    uint8_t p[4 + 5 + 12 + 10] = { 0 };
    const uint16_t len = sizeof(p);
    p[0] = (uint8_t)len; p[1] = (uint8_t)(0x80u | (len >> 8)); p[2] = BNO_CH_REPORTS; p[3] = 7;
    p[4] = 0xFB;                                              /* base timestamp */
    uint8_t *g = &p[9];
    g[0] = BNO_ID_GAME_RV;
    const int16_t qi = 8192, qj = -4096, qk = 0, qr = 14189;  /* Q14 */
    g[4] = (uint8_t)qi; g[5] = (uint8_t)(qi >> 8); g[6] = (uint8_t)qj; g[7] = (uint8_t)((uint16_t)qj >> 8);
    g[8] = (uint8_t)qk; g[9] = (uint8_t)(qk >> 8); g[10] = (uint8_t)qr; g[11] = (uint8_t)(qr >> 8);
    uint8_t *w = &p[21];
    w[0] = BNO_ID_GYRO_CAL;
    const int16_t gx = 256, gy = -512, gz = 0;               /* Q9: 0.5, -1.0, 0 rad/s */
    w[4] = (uint8_t)gx; w[5] = (uint8_t)(gx >> 8); w[6] = (uint8_t)gy; w[7] = (uint8_t)((uint16_t)gy >> 8);
    w[8] = 0; w[9] = (uint8_t)(gz >> 8);
    BnoParse_t r;
    memset(&r, 0, sizeof(r));
    CHECK(Bno_ParsePacket(p, (uint16_t)sizeof(p), &r) == 3u);
    CHECK(fabsf(r.q[0] - 14189.0f / 16384.0f) < 1e-6f && fabsf(r.q[1] - 0.5f) < 1e-6f && fabsf(r.q[2] + 0.25f) < 1e-6f);
    CHECK(fabsf(r.gyro[0] - 0.5f) < 1e-6f && fabsf(r.gyro[1] + 1.0f) < 1e-6f);
    p[2] = 0;                                                  /* advertisement channel: ignored */
    CHECK(Bno_ParsePacket(p, (uint16_t)sizeof(p), &r) == 0u);
    uint8_t c[21];
    CHECK(Bno_BuildSetFeature(c, 5, BNO_ID_GAME_RV, 5000) == 21 && c[0] == 21 && c[2] == BNO_CH_CONTROL && c[4] == 0xFD &&
          c[5] == BNO_ID_GAME_RV && c[9] == 0x88 && c[10] == 0x13);
}

int main(void)
{
    test_ik_golden();
    test_ik_sign_and_steps();
    test_mount();
    test_ctrl();
    test_closed_loop();
    test_sts_generic();
    test_bno_parse();
    printf(fails ? "test_stage2: %d FAILED\n" : "test_stage2: all passed\n", fails);
    return fails ? 1 : 0;
}
