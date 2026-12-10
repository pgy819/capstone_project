/**
 * link_proto.c — packet v2 encode / decode / resynchronising parser (see link_proto.h)
 * Shared by the STM32 firmware and the RPi runtime; keep it pure C99.
 */
#include "link_proto.h"

#include <string.h>

uint16_t Link_Crc16(const uint8_t *p, uint32_t n)
{
    uint16_t crc = 0xFFFFu;
    for (uint32_t i = 0u; i < n; i++) {
        crc ^= (uint16_t)((uint16_t)p[i] << 8);
        for (int k = 0; k < 8; k++) {
            crc = (crc & 0x8000u) ? (uint16_t)((crc << 1) ^ 0x1021u) : (uint16_t)(crc << 1);
        }
    }
    return crc;
}

static void put16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)(v >> 8);
}

static uint16_t get16(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static void seal(uint8_t *f)
{
    put16(&f[14], Link_Crc16(&f[2], 12u));
}

static int crc_ok(const uint8_t *f)
{
    return Link_Crc16(&f[2], 12u) == get16(&f[14]);
}

void Link_EncodeAim(uint8_t out[LINK_FRAME_LEN], const LinkAim_t *a)
{
    out[0] = LINK_SYNC0;
    out[1] = LINK_SYNC1_DOWN;
    out[2] = LINK_TYPE_AIM;
    out[3] = a->seq;
    out[4] = a->mode;
    out[5] = a->flags;
    put16(&out[6], (uint16_t)a->err_pan);
    put16(&out[8], (uint16_t)a->err_tilt);
    put16(&out[10], (uint16_t)a->rate_pan);
    put16(&out[12], (uint16_t)a->rate_tilt);
    seal(out);
}

void Link_EncodeStatus(uint8_t out[LINK_FRAME_LEN], const LinkStatus_t *s)
{
    out[0] = LINK_SYNC0;
    out[1] = LINK_SYNC1_UP;
    out[2] = LINK_TYPE_STATUS;
    out[3] = s->seq_echo;
    out[4] = (uint8_t)((s->guard & LINK_G_STATE_MASK) | (s->laser ? LINK_G_LASER : 0u));
    out[5] = s->flags;
    put16(&out[6], s->pan_goal);
    put16(&out[8], s->tilt_goal);
    put16(&out[10], s->rx_ok);
    put16(&out[12], s->rx_err);
    seal(out);
}

void Link_EncodeGain(uint8_t out[LINK_FRAME_LEN], const LinkGain_t *g)
{
    out[0] = LINK_SYNC0;
    out[1] = LINK_SYNC1_DOWN;
    out[2] = LINK_TYPE_GAIN;
    out[3] = g->seq;
    out[4] = g->db_pan;
    out[5] = g->db_tilt;
    put16(&out[6], g->kp_pan);
    put16(&out[8], g->kd_pan);
    put16(&out[10], g->kp_tilt);
    put16(&out[12], g->kd_tilt);
    seal(out);
}

int Link_DecodeGain(const uint8_t f[LINK_FRAME_LEN], LinkGain_t *g)
{
    if (f[0] != LINK_SYNC0 || f[1] != LINK_SYNC1_DOWN || f[2] != LINK_TYPE_GAIN || !crc_ok(f)) {
        return 0;
    }
    g->seq     = f[3];
    g->db_pan  = f[4];
    g->db_tilt = f[5];
    g->kp_pan  = get16(&f[6]);
    g->kd_pan  = get16(&f[8]);
    g->kp_tilt = get16(&f[10]);
    g->kd_tilt = get16(&f[12]);
    return 1;
}

int Link_DecodeAim(const uint8_t f[LINK_FRAME_LEN], LinkAim_t *a)
{
    if (f[0] != LINK_SYNC0 || f[1] != LINK_SYNC1_DOWN || f[2] != LINK_TYPE_AIM || !crc_ok(f)) {
        return 0;
    }
    if (f[4] > LINK_MODE_MAX) {
        return 0;
    }
    a->seq       = f[3];
    a->mode      = f[4];
    a->flags     = f[5];
    a->err_pan   = (int16_t)get16(&f[6]);
    a->err_tilt  = (int16_t)get16(&f[8]);
    a->rate_pan  = (int16_t)get16(&f[10]);
    a->rate_tilt = (int16_t)get16(&f[12]);
    return 1;
}

int Link_DecodeStatus(const uint8_t f[LINK_FRAME_LEN], LinkStatus_t *s)
{
    if (f[0] != LINK_SYNC0 || f[1] != LINK_SYNC1_UP || f[2] != LINK_TYPE_STATUS || !crc_ok(f)) {
        return 0;
    }
    s->seq_echo  = f[3];
    s->guard     = (uint8_t)(f[4] & LINK_G_STATE_MASK);
    s->laser     = (uint8_t)((f[4] & LINK_G_LASER) ? 1u : 0u);
    s->flags     = f[5];
    s->pan_goal  = get16(&f[6]);
    s->tilt_goal = get16(&f[8]);
    s->rx_ok     = get16(&f[10]);
    s->rx_err    = get16(&f[12]);
    return 1;
}

void Link_ParserInit(LinkParser_t *p, uint8_t sync1)
{
    memset(p, 0, sizeof(*p));
    p->sync1 = sync1;
}

static void drop_first(LinkParser_t *p)
{
    memmove(p->win, p->win + 1, (size_t)(p->n - 1u));
    p->n--;
}

/* keep the window starting at a possible header: "AA <sync1>" (handles "AA AA 55" and garbage) */
static void trim(LinkParser_t *p)
{
    for (;;) {
        if (p->n >= 1u && p->win[0] != LINK_SYNC0) { drop_first(p); continue; }
        if (p->n >= 2u && p->win[1] != p->sync1)   { drop_first(p); continue; }
        break;
    }
}

int Link_ParseByte(LinkParser_t *p, uint8_t b, uint8_t out[LINK_FRAME_LEN])
{
    p->win[p->n++] = b;            /* n < LINK_FRAME_LEN here: a full window is always consumed below */
    trim(p);
    if (p->n < LINK_FRAME_LEN) {
        return 0;
    }
    if (crc_ok(p->win)) {
        memcpy(out, p->win, LINK_FRAME_LEN);
        p->frames++;
        p->n = 0u;
        return 1;
    }
    p->crc_err++;
    drop_first(p);                 /* resynchronise on the next header inside the window */
    trim(p);
    return 0;
}

void Link_EncodePos(uint8_t out[LINK_FRAME_LEN], const LinkPos_t *p)
{
    out[0] = LINK_SYNC0;
    out[1] = LINK_SYNC1_UP;
    out[2] = LINK_TYPE_POS;
    out[3] = p->cnt;
    put16(&out[4], p->pan_pos);
    put16(&out[6], p->tilt_pos);
    put16(&out[8], p->pan_age);
    put16(&out[10], p->tilt_age);
    out[12] = p->reads_ok;
    out[13] = p->reads_fail;
    seal(out);
}

int Link_DecodePos(const uint8_t f[LINK_FRAME_LEN], LinkPos_t *p)
{
    if (f[0] != LINK_SYNC0 || f[1] != LINK_SYNC1_UP || f[2] != LINK_TYPE_POS || !crc_ok(f)) {
        return 0;
    }
    p->cnt        = f[3];
    p->pan_pos    = get16(&f[4]);
    p->tilt_pos   = get16(&f[6]);
    p->pan_age    = get16(&f[8]);
    p->tilt_age   = get16(&f[10]);
    p->reads_ok   = f[12];
    p->reads_fail = f[13];
    return 1;
}

static void head(uint8_t *f, uint8_t sync1, uint8_t type)
{
    for (uint32_t i = 0u; i < LINK_FRAME_LEN; i++) { f[i] = 0u; }
    f[0] = LINK_SYNC0;
    f[1] = sync1;
    f[2] = type;
}

void Link_EncodeS2(uint8_t out[LINK_FRAME_LEN], const LinkS2_t *s)
{
    head(out, LINK_SYNC1_UP, LINK_TYPE_S2);
    out[3] = (uint8_t)((s->state & 0x0Fu) | (uint8_t)(s->fault << 4));
    out[4] = s->flags;
    out[5] = s->imu_drops;
    put16(&out[6], (uint16_t)s->tilt_r);
    put16(&out[8], (uint16_t)s->tilt_p);
    put16(&out[10], (uint16_t)s->u_r);
    put16(&out[12], (uint16_t)s->u_p);
    seal(out);
}

int Link_DecodeS2(const uint8_t f[LINK_FRAME_LEN], LinkS2_t *s)
{
    if (f[0] != LINK_SYNC0 || f[1] != LINK_SYNC1_UP || f[2] != LINK_TYPE_S2 || !crc_ok(f)) {
        return 0;
    }
    s->state     = (uint8_t)(f[3] & 0x0Fu);
    s->fault     = (uint8_t)(f[3] >> 4);
    s->flags     = f[4];
    s->imu_drops = f[5];
    s->tilt_r    = (int16_t)get16(&f[6]);
    s->tilt_p    = (int16_t)get16(&f[8]);
    s->u_r       = (int16_t)get16(&f[10]);
    s->u_p       = (int16_t)get16(&f[12]);
    return 1;
}

void Link_EncodeS2Legs(uint8_t out[LINK_FRAME_LEN], const LinkS2Legs_t *l)
{
    head(out, LINK_SYNC1_UP, LINK_TYPE_S2LEGS);
    out[3] = l->temp[0];
    out[4] = l->temp[1];
    out[5] = l->temp[2];
    out[6] = l->volt_min_dv;
    out[7] = l->load_max_pct;
    out[8] = l->imu_age_ms;
    out[9] = l->imu_recoveries;
    out[10] = l->auto_restarts;
    out[11] = l->diag;
    out[12] = l->read_fail;
    out[13] = l->isr_max_10us;
    seal(out);
}

int Link_DecodeS2Legs(const uint8_t f[LINK_FRAME_LEN], LinkS2Legs_t *l)
{
    if (f[0] != LINK_SYNC0 || f[1] != LINK_SYNC1_UP || f[2] != LINK_TYPE_S2LEGS || !crc_ok(f)) {
        return 0;
    }
    l->temp[0] = f[3];
    l->temp[1] = f[4];
    l->temp[2] = f[5];
    l->volt_min_dv = f[6];
    l->load_max_pct = f[7];
    l->imu_age_ms = f[8];
    l->imu_recoveries = f[9];
    l->auto_restarts = f[10];
    l->diag = f[11];
    l->read_fail = f[12];
    l->isr_max_10us = f[13];
    return 1;
}

void Link_EncodeS2Cmd(uint8_t out[LINK_FRAME_LEN], const LinkS2Cmd_t *c)
{
    head(out, LINK_SYNC1_DOWN, LINK_TYPE_S2CMD);
    out[3] = c->seq;
    out[4] = c->cmd;
    seal(out);
}

int Link_DecodeS2Cmd(const uint8_t f[LINK_FRAME_LEN], LinkS2Cmd_t *c)
{
    if (f[0] != LINK_SYNC0 || f[1] != LINK_SYNC1_DOWN || f[2] != LINK_TYPE_S2CMD || !crc_ok(f)) {
        return 0;
    }
    c->seq = f[3];
    c->cmd = f[4];
    return 1;
}
