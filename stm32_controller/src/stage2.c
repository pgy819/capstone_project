/**
 * stage2.c — Stage 2 supervisor, console and calibration store. See stage2.h.
 *
 * Timing (TIM2, 2 ms): one IK (warm-started Newton, 1 iteration typical) + mount + leveller,
 * a handful of float trig calls; measured by "s2 stat" (isr_us max / avg of the whole TIM2 handler).
 * Thread <-> TIM2: requests are single volatile bytes consumed by TIM2; configuration (mount,
 * directions, gains) is written by the thread with the TIM2 interrupt masked.
 */
#if defined(LOS_STAGE2) && !defined(LOS_HOST_TEST) && !defined(LOS_SYSID)
#include "stage2.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#include "bno085.h"
#include "feetech_sts.h"
#include "protocol.h"
#include "servo_bus.h"
#include "stage2_kin.h"
#include "stm32f4xx_hal.h"

extern UART_HandleTypeDef huart2;

/* ---------------------------------------------------------------------------------------------- */
/* parameters                                                                                      */
/* ---------------------------------------------------------------------------------------------- */
#define S2_TICK_S            0.002f
#define S2_SPEED             STS_DEFAULT_SPEED
#define S2_RAMP_STEPS_TICK   (30.0f * 4096.0f / 360.0f * S2_TICK_S)   /* 30 deg/s crank */
#define S2_FAR_LIMIT         (S2_STEP_LIMIT + 100)                    /* refuse torque beyond this */
#define S2_IMU_HOLD_MS       25u          /* 5 report periods */
#define S2_IMU_FAULT_MS      500u
/* 12-10: IMU gaps (loose INT contact, noise from the legs) no longer drop the legs. RUN -> neutral at the
   ramp speed, RUN again after the IMU has been fresh for S2_IMU_RESUME_TICKS. Only more than
   S2_IMU_DROP_MAX gaps within S2_IMU_DROP_WIN_TICKS give the old fault (legs off). */
#define S2_IMU_RESUME_TICKS  150u         /* 0.3 s of fresh samples before RUN again */
#define S2_IMU_ENTER_TICKS   25u          /* RUN needs at least 50 ms of fresh samples in any case */
#define S2_IMU_DROP_MAX      6u
#define S2_IMU_DROP_WIN_TICKS 30000u      /* 60 s */
#define S2_TEMP_TRIP_READS   2u           /* consecutive reads over the limit (one bad read was seen: 90 C, err 0) */
#define S2_STATUS_EVERY      25u          /* one status READ per 50 ms -> each leg every 150 ms */
#define S2_TORQUE_REPEAT     25u
#define S2_VOLT_FRAC_PCT     80u          /* low-voltage fault below 80 % of the supply measured at boot */
#define S2_VOLT_FLOOR_DV     50u          /* never below 5.0 V (servo's own minimum-voltage limit) */
#define S2_VOLT_FALLBACK_DV  60u          /* boot read failed: 6.0 V (works for 7.4 V and 12 V servos) */
#define S2_TEMP_MAX_C        65u
#define S2_LOAD_MAX_PERMIL   800          /* 80.0 %, 3 consecutive reads */
#define S2_READ_FAIL_MAX     10u
#define S2_DIRTEST_STEPS     50
#define S2_DIRTEST_TICKS     1500u        /* 3 s */
#define S2_CAL_MS            2000u
#define S2_CAL_GYRO_MAX_DPS  15.0f        /* default limit on the MEAN rate during a capture (hand-held capture is
                                             fine: 400 samples are averaged); 's2 cal tol 5' for a strict mounted one */
#define S2_CAL_OVER_PCT      10u          /* and at most 10 % of the samples above the limit (spikes are fine) */

#define DEFAULT_KP           0.76f        /* reference gains [VERIFY: re-tune on this mechanism] */
#define DEFAULT_KI           32.0f
#define DEFAULT_KD           0.008f
#define DEADBAND_RAD         0.0017453f   /* 0.1 deg */
#define CMD_RATE_RADS        2.0944f      /* 120 deg/s platform command slew */

static const uint8_t k_ids[3] = { 3u, 4u, 5u };

/* fault codes */
enum { F_NONE = 0, F_IMU, F_IK, F_VOLT, F_TEMP, F_LOAD, F_ERRBITS, F_READS, F_START_RANGE, F_NO_LEGS };
static const char *const k_fault_name[] = { "none", "imu stale", "ik", "low voltage", "over temperature",
                                            "overload", "servo error bits", "status reads failing",
                                            "crank out of range at start", "legs not answering" };
static const char *const k_state_name[] = { "OFF", "RECOVER", "RAMP_IN", "NEUTRAL", "RUN", "RAMP_OUT", "ESTOP" };

/* ---------------------------------------------------------------------------------------------- */
/* flash record (sector 7)                                                                         */
/* ---------------------------------------------------------------------------------------------- */
#define S2_FLASH_ADDR        0x08060000u
#define S2_FLASH_SECTOR      FLASH_SECTOR_7
#define S2_REC_MAGIC         0x53324331u  /* "S2C1" */

typedef struct {
    uint32_t magic;
    uint32_t flags;                       /* bit0 mount valid, bit1 dir valid */
    float    R[3][3];
    int32_t  dir[3];
    float    kp, ki, kd;
    uint32_t crc;
} S2Record_t;

/* ---------------------------------------------------------------------------------------------- */
/* state                                                                                           */
/* ---------------------------------------------------------------------------------------------- */
typedef struct {
    uint16_t pos;
    int16_t  load;                        /* 0.1 %, signed */
    uint8_t  volt_dv, temp, status, err;
    uint8_t  fresh;                       /* set on every good read */
    uint8_t  over_load;
    uint8_t  over_temp;
} LegStatus_t;

static S2Mount_t   g_mount;
static int8_t      g_dir[3] = { 1, 1, 1 };
static S2CtrlCfg_t g_cfg = { DEFAULT_KP, DEFAULT_KI, DEFAULT_KD, DEADBAND_RAD, S2_TILT_MAX_RAD, CMD_RATE_RADS };
static volatile uint8_t g_mount_ok, g_dir_ok, g_imu_ok, g_legs_ok;
static volatile uint8_t g_vmin_dv = S2_VOLT_FALLBACK_DV;   /* low-voltage threshold [0.1 V] */
static uint8_t g_vboot_dv;                                 /* leg supply measured at boot [0.1 V] */

/* TIM2-owned */
static volatile S2State_t g_state = S2S_OFF;
static volatile uint8_t   g_fault = F_NONE;
static uint32_t  g_tick, g_ticks_in_state;
static float     g_goal[3] = { S2_NEUTRAL, S2_NEUTRAL, S2_NEUTRAL };
static S2Ctrl_t  g_ctrl;
static float     g_guess[3];
static LegStatus_t g_leg[3];
static uint8_t   g_rr, g_read_fail;
static uint8_t   g_was_estop;
static volatile uint8_t g_fault_id;     /* leg that tripped a status fault, 0 = none */
static LegStatus_t g_fault_leg;
static uint16_t  g_dirtest_ticks;
static uint8_t   g_dirtest_leg = 0xFFu;

/* telemetry snapshot (TIM2 writes, thread reads; float stores are atomic) */
static volatile float    t_tilt[2], t_u[2], t_yaw;
static volatile uint16_t t_steps[3];
static volatile uint32_t t_imu_age_ms;
static volatile uint8_t  t_flags;         /* bit0 hold, bit1 saturated, bit2 base beyond 20 deg, bit3 step clip */
static volatile uint32_t g_isr_max, g_isr_avg;

/* thread -> TIM2 requests */
static volatile uint8_t req_start, req_stop, req_dirtest = 0xFFu;
static volatile uint8_t g_level_on = 0u;     /* boot = hold neutral; 's2 level on' starts RUN */
static volatile uint8_t g_imu_wait;          /* RUN left because of an IMU gap: resume when fresh again */
static volatile uint8_t g_imu_drops;         /* IMU gaps ridden out since boot (wraps) */
static uint32_t g_drop_tick[S2_IMU_DROP_MAX + 1u];
static uint8_t  g_drop_i;
static uint32_t g_imu_fresh_ticks;           /* consecutive ticks with a sample younger than S2_IMU_HOLD_MS */
/* 12-10 automatic recovery (exhibition): from OFF after a transient fault, once its cause is gone.
   Not for overload / servo error bits / crank out of range / legs missing: a person must look. */
#define S2_AUTO_COOL_TICKS      2500u     /* 5 s in OFF before a retry */
#define S2_AUTO_COOL_TEMP_TICKS 30000u    /* 60 s after an over-temperature */
#define S2_AUTO_IMU_OK_TICKS    500u      /* IMU fresh for 1 s */
#define S2_AUTO_MAX             3u        /* retries per window; more -> stay OFF ('gave up') */
#define S2_AUTO_WIN_TICKS       300000u   /* 10 min */
static volatile uint8_t g_auto_en = 1u;
static volatile uint8_t g_auto_gaveup;
static volatile uint8_t g_auto_restarts;     /* since boot (wraps) */
static volatile uint8_t g_last_fault;        /* most recent fault code, kept after a restart */
static uint32_t g_auto_tick[S2_AUTO_MAX + 1u];
static uint32_t g_auto_i;
static volatile uint8_t g_req_imu_init;      /* web: re-initialise the IMU (done in Stage2_Poll) */
static uint8_t  g_imu_init_resume;           /* levelling was on when it was asked: turn it back on */

/* step test ('s2 step'): reference tilt injected into the leveller, response recorded at 250 Hz.
   TIM2 writes the buffer while st_state == 1; the thread reads it only when st_state is 2 or 3. */
#define ST_MAX        1000u               /* 4 s at 250 Hz, 8 KB */
#define ST_ABORT_RAD  0.20943951f         /* 12 deg tracking error -> abort, levelling off */
static int16_t  st_buf[ST_MAX][4];        /* tilt r, tilt p, u r, u p [0.01 deg] */
static volatile uint8_t  st_state;        /* 0 idle, 1 running, 2 done, 3 aborted */
static volatile uint16_t st_n;
static uint8_t  st_axis;
static float    st_amp;                   /* rad */
static uint16_t st_pre, st_hold;          /* samples */
static uint32_t st_k;
static volatile float g_sp[2];            /* reference tilt [rad], 0 outside a step test */

/* ---------------------------------------------------------------------------------------------- */
/* console output: ring buffer pumped by interrupt-driven TX (never blocks the thread loop)        */
/* ---------------------------------------------------------------------------------------------- */
#define VCP_TX_SIZE 1024u
static uint8_t  s_tx[VCP_TX_SIZE];
static uint32_t s_tx_head, s_tx_tail, s_tx_inflight;
static uint8_t  s_rx_byte;
static uint8_t  s_rx_ring[64];
static volatile uint8_t s_rx_head, s_rx_tail;
static char     s_line[64];
static uint8_t  s_line_n;

static void vput(const char *s)
{
    while (*s) {
        const uint32_t nh = (s_tx_head + 1u) % VCP_TX_SIZE;
        if (nh == s_tx_tail) {
            return;                       /* full: drop */
        }
        s_tx[s_tx_head] = (uint8_t)*s++;
        s_tx_head = nh;
    }
}

static void vput_i(int32_t v)
{
    char b[12];
    int k = 0;
    uint32_t u = (v < 0) ? (uint32_t)(-v) : (uint32_t)v;
    do { b[k++] = (char)('0' + (u % 10u)); u /= 10u; } while (u && k < 11);
    if (v < 0) { b[k++] = '-'; }
    char o[13];
    int j = 0;
    while (k) { o[j++] = b[--k]; }
    o[j] = 0;
    vput(o);
}

static void vput_f(float v, int dec)
{
    if (!(v == v)) { vput("nan"); return; }
    int32_t scale = 1;
    for (int i = 0; i < dec; i++) { scale *= 10; }
    int32_t x = (int32_t)lroundf(v * (float)scale);
    if (x < 0) { vput("-"); x = -x; }
    vput_i(x / scale);
    if (dec) {
        vput(".");
        char f[8];
        int32_t r = x % scale;
        for (int i = dec - 1; i >= 0; i--) { f[i] = (char)('0' + r % 10); r /= 10; }
        f[dec] = 0;
        vput(f);
    }
}

static void vcp_pump(void)
{
    if (huart2.gState != HAL_UART_STATE_READY) {
        return;
    }
    if (s_tx_inflight) {
        s_tx_tail = (s_tx_tail + s_tx_inflight) % VCP_TX_SIZE;
        s_tx_inflight = 0u;
    }
    if (s_tx_head == s_tx_tail) {
        return;
    }
    const uint32_t n = (s_tx_head > s_tx_tail) ? (s_tx_head - s_tx_tail) : (VCP_TX_SIZE - s_tx_tail);
    if (HAL_UART_Transmit_IT(&huart2, &s_tx[s_tx_tail], (uint16_t)n) == HAL_OK) {
        s_tx_inflight = n;
    }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART2) {
        const uint8_t nh = (uint8_t)((s_rx_head + 1u) % sizeof(s_rx_ring));
        if (nh != s_rx_tail) {
            s_rx_ring[s_rx_head] = s_rx_byte;
            s_rx_head = nh;
        }
        (void)HAL_UART_Receive_IT(&huart2, &s_rx_byte, 1u);
    }
}

/* 12-16 field: the console went deaf mid-autotune (no reply, no PREVIOUS RUN record). TIM2 runs at a
   higher priority for up to ~100 us with Stage 1 + 2 on the bus, longer than one byte at 115200 (87 us),
   so two bytes arriving inside it overrun USART2 (ORE). HAL then aborts the 1-byte receive and calls
   HAL_UART_ErrorCallback instead of RxCplt; without a restart the console never receives again.
   Called from HAL_UART_ErrorCallback (main.c) for USART2. */
void Stage2_ConsoleRxError(void)
{
    (void)USART2->SR;                              /* F4: SR then DR read clears ORE/FE/NE */
    (void)USART2->DR;
    (void)HAL_UART_Receive_IT(&huart2, &s_rx_byte, 1u);
}

/* blocking IMU re-init (Bno_Poll recovery, 's2 imu init'): keep the Pi link ring drained */
void Bno_IdleHook(void)
{
    Protocol_Poll();
}

void USART2_IRQHandler(void)
{
    HAL_UART_IRQHandler(&huart2);
}

/* ---------------------------------------------------------------------------------------------- */
/* flash                                                                                           */
/* ---------------------------------------------------------------------------------------------- */
static uint32_t crc32(const uint8_t *p, uint32_t n)
{
    uint32_t c = 0xFFFFFFFFu;
    while (n--) {
        c ^= *p++;
        for (int k = 0; k < 8; k++) { c = (c >> 1) ^ (0xEDB88320u & (uint32_t)(-(int32_t)(c & 1u))); }
    }
    return ~c;
}

static void load_record(void)
{
    const S2Record_t *r = (const S2Record_t *)S2_FLASH_ADDR;
    if (r->magic != S2_REC_MAGIC || r->crc != crc32((const uint8_t *)r, offsetof(S2Record_t, crc))) {
        return;
    }
    if (r->flags & 1u) {
        S2Mount_t m;
        memcpy(m.R, r->R, sizeof(m.R));
        if (S2_MountValid(&m, 1e-3f)) {
            g_mount = m;
            g_mount_ok = 1u;
        }
    }
    if ((r->flags & 2u) && (r->dir[0] == 1 || r->dir[0] == -1) && (r->dir[1] == 1 || r->dir[1] == -1) &&
        (r->dir[2] == 1 || r->dir[2] == -1)) {
        for (int i = 0; i < 3; i++) { g_dir[i] = (int8_t)r->dir[i]; }
        g_dir_ok = 1u;
    }
    if (r->kp > 0.0f && r->kp < 10.0f && r->ki >= 0.0f && r->ki < 500.0f && r->kd >= 0.0f && r->kd < 1.0f) {
        g_cfg.kp = r->kp;
        g_cfg.ki = r->ki;
        g_cfg.kd = r->kd;
    }
}

extern uint32_t _sidata, _sdata, _edata;   /* linker: end of the image in flash */

static int save_record(void)
{
    const uint32_t img_end = (uint32_t)&_sidata + ((uint32_t)&_edata - (uint32_t)&_sdata);
    if (img_end >= S2_FLASH_ADDR) {
        return -1;                        /* the image reaches sector 7: never erase our own code */
    }
    S2Record_t r;
    memset(&r, 0, sizeof(r));
    r.magic = S2_REC_MAGIC;
    r.flags = (g_mount_ok ? 1u : 0u) | (g_dir_ok ? 2u : 0u);
    memcpy(r.R, g_mount.R, sizeof(r.R));
    for (int i = 0; i < 3; i++) { r.dir[i] = g_dir[i]; }
    r.kp = g_cfg.kp; r.ki = g_cfg.ki; r.kd = g_cfg.kd;
    r.crc = crc32((const uint8_t *)&r, offsetof(S2Record_t, crc));

    FLASH_EraseInitTypeDef e;
    uint32_t bad = 0u;
    e.TypeErase = FLASH_TYPEERASE_SECTORS;
    e.Sector = S2_FLASH_SECTOR;
    e.NbSectors = 1u;
    e.VoltageRange = FLASH_VOLTAGE_RANGE_3;
    if (HAL_FLASH_Unlock() != HAL_OK) {
        return -2;
    }
    /* the CPU stalls on flash fetches during the erase (~1-2 s): TIM2 pauses, servos hold their goals */
    HAL_StatusTypeDef st = HAL_FLASHEx_Erase(&e, &bad);
    const uint32_t *w = (const uint32_t *)&r;
    for (uint32_t i = 0u; st == HAL_OK && i < sizeof(r) / 4u; i++) {
        st = HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, S2_FLASH_ADDR + 4u * i, w[i]);
    }
    (void)HAL_FLASH_Lock();
    if (st != HAL_OK || memcmp((const void *)S2_FLASH_ADDR, &r, sizeof(r)) != 0) {
        return -3;
    }
    return 0;
}

/* ---------------------------------------------------------------------------------------------- */
/* crash / hang record: a fixed SRAM block far from .data/.bss (~7 KB) and from the stack top       */
/* (0x20018000 growing down); reset does not clear SRAM, so the next boot can print it.            */
/* ---------------------------------------------------------------------------------------------- */
#define S2_CRASH_ADDR   0x20010000u
#define S2_CRASH_MAGIC  0x43524153u     /* "CRAS" */
typedef struct {
    uint32_t magic, kind;               /* kind 1 = HardFault, 2 = thread loop stuck */
    uint32_t pc, lr, cfsr, hfsr, bfar, where, state, tick;
    uint32_t act2;                      /* kind 2: NVIC->IABR[2] (IRQ 64..95: USART6, DMA2_S6/S7) */
} S2Crash_t;
#define S2_CRASH ((volatile S2Crash_t *)S2_CRASH_ADDR)

static volatile uint8_t  g_where;       /* thread-loop checkpoint (Stage2_Poll steps) */
static volatile uint32_t g_thread_hb;   /* thread-loop heartbeat */

void Stage2_HardFault(const uint32_t *frame)
{
    S2_CRASH->kind = 1u;
    S2_CRASH->pc = frame[6];
    S2_CRASH->lr = frame[5];
    S2_CRASH->cfsr = SCB->CFSR;
    S2_CRASH->hfsr = SCB->HFSR;
    S2_CRASH->bfar = SCB->BFAR;
    S2_CRASH->where = g_where;
    S2_CRASH->state = 0u;
    S2_CRASH->tick = 0u;
    S2_CRASH->magic = S2_CRASH_MAGIC;
    /* fast LD2 blink ~2 s (no HAL: interrupts may be dead), then reset: the next boot prints the record
       and Stage 2 restarts from the present positions */
    for (uint32_t k = 0u; k < 40u; k++) {
        GPIOA->ODR ^= GPIO_PIN_5;
        for (volatile uint32_t i = 0u; i < 400000u; i++) {
        }
    }
    NVIC_SystemReset();
}

/* ---------------------------------------------------------------------------------------------- */
/* TIM2 part                                                                                       */
/* ---------------------------------------------------------------------------------------------- */
static void set_state(S2State_t s)
{
    if (s != g_state) {
        g_state = s;
        g_ticks_in_state = 0u;
    }
}

static void fault(uint8_t code)
{
    if (g_fault == F_NONE) {
        g_fault = code;
        g_last_fault = code;
    }
    if (g_state == S2S_RUN || g_state == S2S_NEUTRAL || g_state == S2S_RAMP_IN) {
        set_state(S2S_RAMP_OUT);
    } else if (g_state == S2S_RECOVER) {
        set_state(S2S_OFF);
    }
}

static uint8_t torque_states(S2State_t s)
{
    return (s == S2S_RAMP_IN || s == S2S_NEUTRAL || s == S2S_RUN || s == S2S_RAMP_OUT) ? 1u : 0u;
}

/* move the goals toward target at the ramp speed (same fraction for all legs); returns 1 when there */
static uint8_t ramp_to(const float *target)
{
    float span = 0.0f;
    for (int i = 0; i < 3; i++) {
        const float d = fabsf(target[i] - g_goal[i]);
        if (d > span) { span = d; }
    }
    if (span <= S2_RAMP_STEPS_TICK) {
        for (int i = 0; i < 3; i++) { g_goal[i] = target[i]; }
        return 1u;
    }
    const float k = S2_RAMP_STEPS_TICK / span;
    for (int i = 0; i < 3; i++) { g_goal[i] += (target[i] - g_goal[i]) * k; }
    return 0u;
}

static void handle_status(void)
{
    uint8_t id, d[STS_STATUS_BLOCK_LEN], err;
    const int r = Bus_TakeRead(&id, d, &err);
    if (r == 0) {
        return;
    }
    if (r < 0) {
        if (++g_read_fail >= S2_READ_FAIL_MAX && torque_states(g_state)) {
            fault(F_READS);
        }
        return;
    }
    g_read_fail = 0u;
    const int i = (int)id - 3;
    if (i < 0 || i > 2) {
        return;
    }
    LegStatus_t *L = &g_leg[i];
    const uint16_t lr = (uint16_t)(d[4] | (d[5] << 8));
    L->pos = (uint16_t)(d[0] | (d[1] << 8));
    L->load = (int16_t)((lr & 0x0400u) ? -(int16_t)(lr & 0x03FFu) : (int16_t)(lr & 0x03FFu));
    L->volt_dv = d[6];
    L->temp = d[7];
    L->status = d[9];
    L->err = err;
    L->fresh = 1u;
    if (!torque_states(g_state)) {
        return;
    }
    const uint8_t f_before = g_fault;
    if (L->status || L->err)            { fault(F_ERRBITS); }
    else if (L->volt_dv < g_vmin_dv)      { fault(F_VOLT); }
    else {
        L->over_temp = (uint8_t)((L->temp >= S2_TEMP_MAX_C) ? L->over_temp + 1u : 0u);
        if (L->over_temp >= S2_TEMP_TRIP_READS) { fault(F_TEMP); }
    }
    L->over_load = (uint8_t)((L->load > S2_LOAD_MAX_PERMIL || L->load < -S2_LOAD_MAX_PERMIL) ? L->over_load + 1u : 0u);
    if (L->over_load >= 3u) {
        fault(F_LOAD);
    }
    if (f_before == F_NONE && g_fault != F_NONE && g_fault_id == 0u) {
        g_fault_leg = *L;                /* keep the exact reading that tripped */
        g_fault_id = id;
    }
}

static uint32_t imu_age_ms(void)
{
    BnoSample_t s;
    if (!Bno_Latest(&s)) {
        return 0xFFFFFFFFu;
    }
    const int32_t dcyc = (int32_t)(DWT->CYCCNT - s.t_cyc);
    return (dcyc > 0) ? (uint32_t)dcyc / (SystemCoreClock / 1000u) : 0u;
}

static void step_end(uint8_t st);

/* TIM2: the IMU went quiet for S2_IMU_FAULT_MS while levelling */
static void imu_lost(void)
{
    g_drop_tick[g_drop_i % (S2_IMU_DROP_MAX + 1u)] = g_tick;
    g_drop_i++;
    g_imu_drops++;
    uint32_t n = 0u;
    for (uint32_t k = 0u; k <= S2_IMU_DROP_MAX && k < g_drop_i; k++) {
        if (g_tick - g_drop_tick[k] < S2_IMU_DROP_WIN_TICKS) { n++; }
    }
    if (n > S2_IMU_DROP_MAX) {
        fault(F_IMU);                     /* gaps keep coming: legs off as before */
        return;
    }
    if (st_state == 1u) { step_end(3u); }
    g_imu_wait = 1u;
    set_state(S2S_RAMP_IN);               /* neutral at the ramp speed; NEUTRAL resumes RUN */
}

static void level_step(void)
{
    BnoSample_t s;
    uint8_t flags = 0u;
    if (!Bno_Latest(&s)) {
        imu_lost();
        return;
    }
    const int32_t dcyc = (int32_t)(DWT->CYCCNT - s.t_cyc);    /* copy taken first; TIM2 outranks the IMU IRQ */
    const uint32_t age_ms = (dcyc > 0) ? (uint32_t)dcyc / (SystemCoreClock / 1000u) : 0u;
    t_imu_age_ms = age_ms;
    if (age_ms > S2_IMU_FAULT_MS) {
        imu_lost();
        return;
    }
    if (age_ms > S2_IMU_HOLD_MS) {
        S2_CtrlHold(&g_ctrl);
        flags |= 1u;
    } else {
        float tilt[2], gp[3];
        S2_PlatformTilt(&g_mount, s.q, &tilt[0], &tilt[1]);
        S2_GyroToPlatform(&g_mount, s.gyro, gp);
        const float rel[2] = { tilt[0] - g_sp[0], tilt[1] - g_sp[1] };   /* g_sp = 0 except in 's2 step' */
        S2_CtrlStep(&g_ctrl, &g_cfg, rel, gp, S2_TICK_S);
        t_tilt[0] = tilt[0];
        t_tilt[1] = tilt[1];
        if (tilt[0] * tilt[0] + tilt[1] * tilt[1] > S2_TILT_MAX_RAD * S2_TILT_MAX_RAD) {
            flags |= 4u;
        }
    }
    if (g_ctrl.saturated) {
        flags |= 2u;
    }
    S2Pose_t p;
    if (S2_Pose(g_ctrl.u[0], g_ctrl.u[1], 0.0f, g_guess, &p) != 0 &&
        S2_Pose(g_ctrl.u[0], g_ctrl.u[1], 0.0f, NULL, &p) != 0) {
        fault(F_IK);
        return;
    }
    g_guess[0] = p.x; g_guess[1] = p.y; g_guess[2] = p.yaw;
    uint16_t st[3];
    if (S2_AlphaToSteps(p.alpha, g_dir, st)) {
        flags |= 8u;
    }
    for (int i = 0; i < 3; i++) { g_goal[i] = (float)st[i]; }
    t_u[0] = g_ctrl.u[0];
    t_u[1] = g_ctrl.u[1];
    t_yaw = p.yaw;
    t_flags = flags;
}

static int16_t cdeg(float rad)
{
    float v = rad * 5729.578f;
    if (v > 32000.0f) { v = 32000.0f; }
    if (v < -32000.0f) { v = -32000.0f; }
    return (int16_t)lroundf(v);
}

static void step_end(uint8_t st)
{
    g_sp[0] = g_sp[1] = 0.0f;
    st_state = st;
}

/* Limit-cycle guard. Hard shaking can kick the leveller into a large, self-sustained oscillation
   (seen on the rig: +-20 deg command, ~1 Hz, not decaying): link play lowers the loop gain at small
   amplitude, so a gain tuned on small steps is too high at large ones, and the 120 deg/s slew adds lag.
   Signature: the command saturates on the disc and reverses direction (> 120 deg) again and again.
   3 reversals within 3 s -> drop the controller state and ramp back to neutral; RUN restarts from 0. */
#define OSC_FLIPS     3u
#define OSC_WINDOW    1500u               /* ticks (3 s) */
static float    osc_dir[2];
static uint8_t  osc_have, osc_flips;
static uint32_t osc_last_flip;
static volatile uint32_t g_osc_resets;

static void osc_reset(void)
{
    osc_have = 0u;
    osc_flips = 0u;
}

static uint8_t osc_guard(void)
{
    if (!g_ctrl.saturated) {
        return 0u;
    }
    const float n = sqrtf(g_ctrl.u[0] * g_ctrl.u[0] + g_ctrl.u[1] * g_ctrl.u[1]);
    if (n < 1e-6f) {
        return 0u;
    }
    const float dx = g_ctrl.u[0] / n, dy = g_ctrl.u[1] / n;
    if (!osc_have) {
        osc_have = 1u;
        osc_dir[0] = dx; osc_dir[1] = dy;
        return 0u;
    }
    if (dx * osc_dir[0] + dy * osc_dir[1] < -0.5f) {
        if ((g_tick - osc_last_flip) > OSC_WINDOW) {
            osc_flips = 0u;
        }
        osc_flips++;
        osc_last_flip = g_tick;
        osc_dir[0] = dx; osc_dir[1] = dy;
        if (osc_flips >= OSC_FLIPS) {
            osc_reset();
            S2_CtrlReset(&g_ctrl);
            g_osc_resets++;
            return 1u;
        }
    }
    return 0u;
}

/* after level_step(): record this tick's response, set the reference for the next one */
static void step_tick(void)
{
    if (st_state != 1u) {
        return;
    }
    if (st_k++ & 1u) {
        return;                           /* 250 Hz */
    }
    const uint32_t i = st_n;
    const float e = t_tilt[st_axis] - g_sp[st_axis];
    st_buf[i][0] = cdeg(t_tilt[0]); st_buf[i][1] = cdeg(t_tilt[1]);
    st_buf[i][2] = cdeg(t_u[0]);    st_buf[i][3] = cdeg(t_u[1]);
    st_n = (uint16_t)(i + 1u);
    if (e > ST_ABORT_RAD || e < -ST_ABORT_RAD || (t_flags & 4u)) {
        g_level_on = 0u;                  /* diverging: back to neutral */
        step_end(3u);
        return;
    }
    const uint32_t j = i + 1u;            /* reference for the next sample */
    if (j >= (uint32_t)st_pre + 2u * st_hold || j >= ST_MAX) {
        step_end(2u);
        return;
    }
    g_sp[st_axis] = (j >= st_pre && j < (uint32_t)st_pre + st_hold) ? st_amp : 0.0f;
}

/* TIM2, state OFF: retry a transient fault once its cause is gone */
static void auto_restart_check(void)
{
    const uint8_t f = g_fault;
    if (!g_auto_en || g_auto_gaveup || !g_level_on || f == F_NONE) {
        return;
    }
    if (!(f == F_IMU || f == F_READS || f == F_TEMP || f == F_VOLT || f == F_IK)) {
        return;
    }
    if (g_ticks_in_state < ((f == F_TEMP) ? S2_AUTO_COOL_TEMP_TICKS : S2_AUTO_COOL_TICKS)) {
        return;
    }
    if (!g_imu_ok || g_imu_fresh_ticks < S2_AUTO_IMU_OK_TICKS) {
        return;                                        /* IMU must be back first */
    }
    for (int i = 0; i < 3; i++) {
        const LegStatus_t *L = &g_leg[i];
        if (!L->fresh || L->status || L->err || (uint32_t)L->temp + 10u >= S2_TEMP_MAX_C ||
            L->volt_dv < (uint8_t)(g_vmin_dv + 2u)) {
            return;                                    /* legs answering, cool, powered */
        }
    }
    uint32_t n = 0u;
    for (uint32_t k = 0u; k <= S2_AUTO_MAX && k < g_auto_i; k++) {
        if (g_tick - g_auto_tick[k] < S2_AUTO_WIN_TICKS) { n++; }
    }
    if (n >= S2_AUTO_MAX) {
        g_auto_gaveup = 1u;                            /* keeps failing: leave it to a person */
        return;
    }
    g_auto_tick[g_auto_i % (S2_AUTO_MAX + 1u)] = g_tick;
    g_auto_i++;
    g_auto_restarts++;
    req_start = 1u;
}

void Stage2_Tick(uint8_t estop)
{
    static const float neutral[3] = { S2_NEUTRAL, S2_NEUTRAL, S2_NEUTRAL };
    static uint32_t hb_seen, hb_still;
    g_tick++;
    g_ticks_in_state++;

    Bno_StormCheck();

    /* thread-loop watchdog: no Stage2_Poll for 5 s -> record where it stopped (printed after a reset);
       Bno_Init can block ~3 s at worst, so 2 s gave false records */
    if (g_thread_hb != hb_seen) {
        hb_seen = g_thread_hb;
        hb_still = 0u;
    } else if (++hb_still == 2500u && S2_CRASH->magic != S2_CRASH_MAGIC) {
        S2_CRASH->kind = 2u;
        S2_CRASH->where = g_where;
        S2_CRASH->state = (uint32_t)g_state;
        S2_CRASH->tick = g_isr_max;                /* kind 2: longest TIM2 handler so far [cycles] */
        S2_CRASH->pc = Bno_Diag()->step;           /* kind 2: pc = Bno_Init step, lr = IMU storms */
        S2_CRASH->lr = Bno_Stats()->storms;
        /* which interrupts were active (preempted by TIM2) / pending: names the one starving the thread */
        S2_CRASH->cfsr = NVIC->IABR[0];
        S2_CRASH->hfsr = NVIC->IABR[1];
        S2_CRASH->bfar = (NVIC->ISPR[0] & 0xFFFFu) | (NVIC->ISPR[1] << 16);
        S2_CRASH->act2 = NVIC->IABR[2];
        S2_CRASH->magic = S2_CRASH_MAGIC;
    }

    if (!g_legs_ok) {
        return;                           /* legs never answered: Stage 2 stays off the bus */
    }
    handle_status();
    g_imu_fresh_ticks = (imu_age_ms() <= S2_IMU_HOLD_MS) ? g_imu_fresh_ticks + 1u : 0u;
    if ((g_tick % S2_STATUS_EVERY) == 0u) {
        Bus_Read(k_ids[g_rr % 3u], STS_ADDR_STATUS_BLOCK, STS_STATUS_BLOCK_LEN);
        g_rr++;
    }

    if (estop) {
        if (g_state != S2S_ESTOP) {
            set_state(S2S_ESTOP);
        }
        g_was_estop = 1u;
    }
    if (req_stop) {
        req_stop = 0u;
        if (torque_states(g_state)) { set_state(S2S_RAMP_OUT); }
    }

    if (st_state == 1u && g_state != S2S_RUN) {
        step_end(3u);
    }

    switch (g_state) {
    case S2S_ESTOP:
        if ((g_ticks_in_state % S2_TORQUE_REPEAT) == 1u) {
            for (int i = 0; i < 3; i++) { Bus_Torque(k_ids[i], 0u); }
        }
        if (!estop && g_was_estop) {      /* software ESTOP released (B1 stays latched until RESET) */
            g_was_estop = 0u;
            for (int i = 0; i < 3; i++) { g_leg[i].fresh = 0u; }
            set_state(S2S_RECOVER);
        }
        return;

    case S2S_OFF:
        if (g_fault != F_START_RANGE && (g_ticks_in_state % S2_TORQUE_REPEAT) == 1u && g_ticks_in_state < 200u) {
            for (int i = 0; i < 3; i++) { Bus_Torque(k_ids[i], 0u); }
        }
        if (!req_start) { auto_restart_check(); }
        if (req_start) {
            req_start = 0u;
            g_fault = F_NONE;
            g_fault_id = 0u;
            for (int i = 0; i < 3; i++) { g_leg[i].fresh = 0u; }
            set_state(S2S_RECOVER);
        }
        return;

    case S2S_RECOVER: {
        /* wait for a fresh present position of every leg (status reads keep running while limp) */
        if (!(g_leg[0].fresh && g_leg[1].fresh && g_leg[2].fresh)) {
            if (g_ticks_in_state > 1000u) { fault(F_READS); }
            return;
        }
        if (g_ticks_in_state < 2000u) {
            g_ticks_in_state = 2000u;     /* positions in hand: start the goal/torque sequence */
            for (int i = 0; i < 3; i++) {
                const int d = (int)g_leg[i].pos - S2_NEUTRAL;
                if (d > S2_FAR_LIMIT || d < -S2_FAR_LIMIT) {
                    g_fault = F_START_RANGE;
                    set_state(S2S_OFF);
                    return;
                }
                g_goal[i] = (float)g_leg[i].pos;
            }
        }
        const uint32_t k = g_ticks_in_state - 2000u;
        if (k < 4u) {                     /* goal = present while still limp */
            for (int i = 0; i < 3; i++) { Bus_Pos(k_ids[i], (uint16_t)(g_goal[i] + 0.5f), S2_SPEED); }
        } else if (k < 8u) {
            if ((k & 1u) == 0u) { for (int i = 0; i < 3; i++) { Bus_Torque(k_ids[i], 1u); } }
        } else {
            set_state(S2S_RAMP_IN);
        }
        return;
    }

    case S2S_RAMP_IN:
        if (ramp_to(neutral)) {
            S2_CtrlReset(&g_ctrl);
            g_guess[0] = g_guess[1] = g_guess[2] = 0.0f;
            set_state(S2S_NEUTRAL);
        }
        break;

    case S2S_NEUTRAL: {
        float tgt[3] = { S2_NEUTRAL, S2_NEUTRAL, S2_NEUTRAL };
        if (req_dirtest < 3u) {
            g_dirtest_leg = req_dirtest;
            req_dirtest = 0xFFu;
            g_dirtest_ticks = 0u;
        }
        if (g_dirtest_leg < 3u) {
            tgt[g_dirtest_leg] += (float)S2_DIRTEST_STEPS;      /* raw +50 steps, no direction sign */
            if (++g_dirtest_ticks > S2_DIRTEST_TICKS) { g_dirtest_leg = 0xFFu; }
        }
        (void)ramp_to(tgt);
        if (g_level_on && g_mount_ok && g_dir_ok && g_imu_ok && g_dirtest_leg >= 3u &&
            g_imu_fresh_ticks >= (g_imu_wait ? S2_IMU_RESUME_TICKS : S2_IMU_ENTER_TICKS) &&
            fabsf(g_goal[0] - S2_NEUTRAL) < 0.5f && fabsf(g_goal[1] - S2_NEUTRAL) < 0.5f &&
            fabsf(g_goal[2] - S2_NEUTRAL) < 0.5f) {
            S2_CtrlReset(&g_ctrl);
            osc_reset();
            g_imu_wait = 0u;
            set_state(S2S_RUN);
        }
        break;
    }

    case S2S_RUN:
        if (!g_level_on || !g_mount_ok || !g_dir_ok) {
            set_state(S2S_RAMP_IN);        /* back to neutral at the ramp speed */
            break;
        }
        level_step();
        step_tick();
        if (g_state == S2S_RUN && osc_guard()) {
            if (st_state == 1u) { step_end(3u); }
            set_state(S2S_RAMP_IN);       /* back to neutral at the ramp speed, then RUN from u = 0 */
        }
        break;

    case S2S_RAMP_OUT:
        if (ramp_to(neutral)) {
            for (int i = 0; i < 3; i++) { Bus_Torque(k_ids[i], 0u); }
            set_state(S2S_OFF);
            return;
        }
        break;
    }

    if (torque_states(g_state)) {
        for (int i = 0; i < 3; i++) {
            const uint16_t p = (uint16_t)(g_goal[i] + 0.5f);
            Bus_Pos(k_ids[i], p, S2_SPEED);
            t_steps[i] = p;
        }
    }
}

void Stage2_IsrCycles(uint32_t cycles)
{
    if (cycles > g_isr_max) { g_isr_max = cycles; }
    g_isr_avg = g_isr_avg - (g_isr_avg >> 6) + (cycles >> 6);      /* ~64-tick moving average [cycles] */
}

S2State_t Stage2_State(void)
{
    return g_state;
}

/* thread context: web page (Pi -> S2CMD frame) */
void Stage2_Command(uint8_t cmd)
{
    if (cmd == LINK_S2CMD_LEVEL_ON) {
        g_level_on = 1u;
        if (g_state == S2S_OFF && g_fault != F_START_RANGE && g_fault != F_NO_LEGS) { req_start = 1u; }
    } else if (cmd == LINK_S2CMD_LEVEL_OFF) {
        g_level_on = 0u;
    } else if (cmd == LINK_S2CMD_RESTART) {
        g_level_on = 1u;
        g_auto_gaveup = 0u;
        if (g_state == S2S_OFF) { req_start = 1u; }
    } else if (cmd == LINK_S2CMD_IMU_INIT) {
        g_req_imu_init = 1u;
    } else if (cmd == LINK_S2CMD_AUTO_ON) {
        g_auto_en = 1u;
        g_auto_gaveup = 0u;
    } else if (cmd == LINK_S2CMD_AUTO_OFF) {
        g_auto_en = 0u;
    }
}

/* thread context: web 'IMU re-init'. Levelling goes off first (RUN -> NEUTRAL: legs hold neutral,
   the platform never moves on a dead IMU); the 3 s retry in Stage2_Poll then runs Bno_Init (it only
   runs outside RUN), and levelling is turned back on once the IMU answers. */
static void imu_init_poll(void)
{
    if (g_req_imu_init) {
        g_req_imu_init = 0u;
        g_imu_init_resume = g_level_on;
        g_level_on = 0u;
        g_imu_ok = 0u;                                 /* forces a re-init */
        vput("[s2] web: imu re-init requested\r\n");
    }
    if (g_imu_init_resume && g_imu_ok && g_state != S2S_RUN) {
        g_imu_init_resume = 0u;
        Stage2_Command(LINK_S2CMD_LEVEL_ON);
    }
}

static int16_t cdeg_sat(float rad)
{
    float c = rad * (18000.0f / 3.14159265f);
    if (c > 32000.0f) { c = 32000.0f; }
    if (c < -32000.0f) { c = -32000.0f; }
    return (int16_t)c;
}

/* thread context: uplink telemetry */
void Stage2_Telemetry(LinkS2_t *s, LinkS2Legs_t *l)
{
    const uint32_t age = imu_age_ms();
    s->state = (uint8_t)g_state;
    s->fault = g_fault;
    s->flags = (uint8_t)((g_level_on ? 1u : 0u) | (age <= S2_IMU_HOLD_MS ? 2u : 0u) |
                         ((t_flags & 1u) ? 4u : 0u) | ((t_flags & 2u) ? 8u : 0u) | ((t_flags & 4u) ? 16u : 0u) |
                         (g_imu_wait ? 32u : 0u));
    s->imu_drops = g_imu_drops;
    const uint8_t run = (g_state == S2S_RUN) ? 1u : 0u;
    s->tilt_r = run ? cdeg_sat(t_tilt[0]) : 0;
    s->tilt_p = run ? cdeg_sat(t_tilt[1]) : 0;
    s->u_r = run ? cdeg_sat(t_u[0]) : 0;
    s->u_p = run ? cdeg_sat(t_u[1]) : 0;
    uint8_t vmin = 255u, lmax = 0u;
    for (int i = 0; i < 3; i++) {
        l->temp[i] = g_leg[i].temp;
        if (g_leg[i].volt_dv && g_leg[i].volt_dv < vmin) { vmin = g_leg[i].volt_dv; }
        const int16_t a = (int16_t)(g_leg[i].load < 0 ? -g_leg[i].load : g_leg[i].load);   /* 0.1 % */
        if (a / 10 > lmax) { lmax = (uint8_t)(a / 10 > 255 ? 255 : a / 10); }
    }
    l->volt_min_dv = (vmin == 255u) ? 0u : vmin;
    l->load_max_pct = lmax;
    l->imu_age_ms = (uint8_t)(age > 255u ? 255u : age);
    l->imu_recoveries = (uint8_t)Bno_Stats()->recoveries;
    l->auto_restarts = g_auto_restarts;
    l->diag = (uint8_t)((g_last_fault & 0x0Fu) | (g_auto_en ? 0x10u : 0u) | (g_auto_gaveup ? 0x20u : 0u) |
                        (g_imu_ok ? 0x40u : 0u));
    l->read_fail = (uint8_t)Bus_Stats()->read_fail;
    const uint32_t us = g_isr_max / (SystemCoreClock / 1000000u);
    l->isr_max_10us = (uint8_t)((us / 10u) > 255u ? 255u : (us / 10u));
}

/* ---------------------------------------------------------------------------------------------- */
/* init                                                                                            */
/* ---------------------------------------------------------------------------------------------- */
static void say(const char *s)
{
    (void)HAL_UART_Transmit(&huart2, (const uint8_t *)s, (uint16_t)strlen(s), 100u);
}

static const char *const k_imu_err[] = { "ok", "I2C peripheral init", "no ACK at 0x4A/0x4B",
                                         "no packet from the hub after reset", "command write failed",
                                         "no Game RV report" };

static void cat_u(char *out, uint32_t v)
{
    char t[11], o[11];
    int k = 0, j = 0;
    do { t[k++] = (char)('0' + v % 10u); v /= 10u; } while (v && k < 10);
    while (k) { o[j++] = t[--k]; }
    o[j] = 0;
    strcat(out, o);
}

/* human-readable Bno_Init result; out must hold ~360 chars */
static void imu_diag_text(int r, char *out)
{
    const BnoDiag_t *d = Bno_Diag();
    char num[8];
    strcpy(out, "imu: ");
    strcat(out, (r <= 0 && r >= -5) ? k_imu_err[-r] : "?");
    strcat(out, " | SDA ");
    strcat(out, d->sda_idle ? "hi" : "LOW");
    strcat(out, " SCL ");
    strcat(out, d->scl_idle ? "hi" : "LOW");
    strcat(out, " | INT in reset ");
    strcat(out, d->int_in_reset ? "hi" : "LOW");
    strcat(out, ", after reset ");
    if (d->int_seen) {
        int k = 0, v = d->int_ms;
        char t[6];
        do { t[k++] = (char)('0' + v % 10); v /= 10; } while (v && k < 5);
        int j = 0;
        while (k) { num[j++] = t[--k]; }
        num[j] = 0;
        strcat(out, "low in ");
        strcat(out, num);
        strcat(out, " ms");
    } else {
        strcat(out, "NEVER low");
    }
    strcat(out, " | ACK 4A ");
    strcat(out, d->ack_4a ? "yes" : "no");
    strcat(out, " 4B ");
    strcat(out, d->ack_4b ? "yes" : "no");
    strcat(out, "\r\n      init pkts ");
    cat_u(out, d->pkts);
    strcat(out, " read_err ");
    cat_u(out, d->read_err);
    strcat(out, d->reset_seen ? " reset_msg yes |" : " reset_msg NO |");
    for (uint8_t k = 0u; k < d->hdr_n && k < 6u; k++) {
        strcat(out, " ch");
        cat_u(out, d->hdr_ch[k]);
        strcat(out, d->hdr_cont[k] ? "c/" : "/");
        cat_u(out, d->hdr_len[k]);
        strcat(out, "/");
        cat_u(out, d->hdr_b0[k]);
    }
    strcat(out, "\r\n");
    if (r != 0) {
        strcat(out, "      hint: ");
        if (!d->sda_idle || !d->scl_idle) {
            strcat(out, "a line is held low: SDA/SCL swapped or shorted, or no pull-up / no 3V3 on the board");
        } else if (!d->int_in_reset) {
            strcat(out, "INT low while in reset: INT (D5) not connected to the board's INT pin");
        } else if (!d->ack_4a && !d->ack_4b) {
            strcat(out, d->int_seen ? "hub booted but no ACK: SDA(D14)/SCL(D15) swapped, or PS0/PS1 not at GND"
                                    : "no boot sign: check 3V3/GND, RST (D4), PS0/PS1 at GND");
        } else {
            strcat(out, "bus ok, protocol step failed: send this line");
        }
        strcat(out, "\r\n");
    }
}

void Stage2_Init(void)
{
    char m[160];
    load_record();
    S2_CtrlReset(&g_ctrl);

    /* legs: present positions; torque on at the present position (no jump), TIM2 ramps to neutral */
    uint16_t pos[3] = { 0, 0, 0 };
    uint8_t ok = 0u, far = 0u;
    for (int i = 0; i < 3; i++) {
        uint8_t d[2];
        if (STS_ReadBlocking(k_ids[i], STS_ADDR_PRESENT_POS, 2u, d) || STS_ReadBlocking(k_ids[i], STS_ADDR_PRESENT_POS, 2u, d)) {
            pos[i] = (uint16_t)(d[0] | (d[1] << 8));
            ok |= (uint8_t)(1u << i);
            const int dd = (int)pos[i] - S2_NEUTRAL;
            if (dd > S2_FAR_LIMIT || dd < -S2_FAR_LIMIT) { far = 1u; }
        }
    }
    g_legs_ok = (ok == 7u) ? 1u : 0u;
    if (g_legs_ok) {                      /* supply voltage (register 62) -> low-voltage threshold */
        uint8_t vmin_seen = 0xFFu;
        for (int i = 0; i < 3; i++) {
            uint8_t v;
            if (STS_ReadBlocking(k_ids[i], 62u, 1u, &v) && v < vmin_seen) { vmin_seen = v; }
        }
        if (vmin_seen != 0xFFu && vmin_seen > 0u) {
            g_vboot_dv = vmin_seen;
            uint32_t th = (uint32_t)vmin_seen * S2_VOLT_FRAC_PCT / 100u;
            g_vmin_dv = (uint8_t)((th < S2_VOLT_FLOOR_DV) ? S2_VOLT_FLOOR_DV : th);
        }
    }
    if (!g_legs_ok) {
        g_fault = F_NO_LEGS;
        g_state = S2S_OFF;
        say("stage2: legs ID3/4/5 not all answering -> Stage 2 off the bus\r\n");
    } else if (far) {
        g_fault = F_START_RANGE;
        g_state = S2S_OFF;
        say("stage2: a crank is far outside +-52 deg -> no torque. Check the horn index (2048 = horizontal)\r\n");
    } else {
        uint8_t frame[STS_SYNC_POS_LEN(3)];
        const uint16_t spd[3] = { S2_SPEED, S2_SPEED, S2_SPEED };
        const uint8_t len = STS_BuildSyncPosSpeedN(frame, k_ids, pos, spd, 3u);
        HAL_GPIO_WritePin(STS_DIR_PORT, STS_DIR_PIN, GPIO_PIN_SET);
        (void)HAL_UART_Transmit(&STS_HUART, frame, len, 10u);
        HAL_GPIO_WritePin(STS_DIR_PORT, STS_DIR_PIN, GPIO_PIN_RESET);
        HAL_Delay(2);
        for (int i = 0; i < 3; i++) {
            (void)STS_WriteByteBlocking(k_ids[i], STS_ADDR_TORQUE_ENABLE, 1u);
            HAL_Delay(2);
            g_goal[i] = (float)pos[i];
        }
        g_state = S2S_RAMP_IN;
    }

    if (S2_CRASH->magic == S2_CRASH_MAGIC) {
        static const char hx[] = "0123456789ABCDEF";
        char t[260];
        const uint32_t v[5] = { S2_CRASH->pc, S2_CRASH->lr, S2_CRASH->cfsr, S2_CRASH->hfsr, S2_CRASH->bfar };
        static const char *const nm[5] = { " PC=0x", " LR=0x", " CFSR=0x", " HFSR=0x", " BFAR=0x" };
        strcpy(t, S2_CRASH->kind == 1u ? "PREVIOUS RUN: HardFault" : "PREVIOUS RUN: thread loop stuck > 5 s");
        if (S2_CRASH->kind == 2u) {
            char x[24] = " imu_step=? storms=?";
            x[10] = (char)('0' + (S2_CRASH->pc % 10u));
            x[19] = (char)('0' + (S2_CRASH->lr > 9u ? 9u : S2_CRASH->lr));
            strcat(t, x);
            /* active IRQ numbers (IABR) and pending ones (ISPR, low 16 bits of each word) */
            const uint32_t act[3] = { S2_CRASH->cfsr, S2_CRASH->hfsr, S2_CRASH->act2 };
            strcat(t, " active=");
            uint8_t any = 0u;
            for (int w = 0; w < 3; w++) {
                for (int b = 0; b < 32; b++) {
                    if (act[w] & (1u << b)) {
                        char nn[4];
                        const int irq = w * 32 + b;
                        nn[0] = (char)('0' + irq / 10); nn[1] = (char)('0' + irq % 10); nn[2] = ','; nn[3] = 0;
                        strcat(t, nn);
                        any = 1u;
                    }
                }
            }
            if (!any) { strcat(t, "none"); }
            {
                static const char hx2[] = "0123456789ABCDEF";
                char h[13] = " pend=0x";
                const uint32_t pv = S2_CRASH->bfar;
                h[8] = hx2[(pv >> 12) & 15u]; h[9] = hx2[(pv >> 8) & 15u]; h[10] = hx2[(pv >> 4) & 15u]; h[11] = hx2[pv & 15u]; h[12] = 0;
                strcat(t, h);
            }
            {
                uint32_t us = S2_CRASH->tick / (SystemCoreClock / 1000000u);
                char d[7];
                int k = 0;
                char r[7];
                do { d[k++] = (char)('0' + us % 10u); us /= 10u; } while (us && k < 6);
                int j = 0;
                while (k) { r[j++] = d[--k]; }
                r[j] = 0;
                strcat(t, " isr_max_us=");
                strcat(t, r);
            }
        }
        for (int k = 0; k < 5 && S2_CRASH->kind == 1u; k++) {
            char h[9];
            for (int j = 0; j < 8; j++) { h[j] = hx[(v[k] >> (28 - 4 * j)) & 15u]; }
            h[8] = 0;
            strcat(t, nm[k]);
            strcat(t, h);
        }
        strcat(t, " where=");
        { char w[2] = { (char)('0' + (S2_CRASH->where % 10u)), 0 }; strcat(t, w); }
        strcat(t, " (send this line)\r\n");
        say(t);
        S2_CRASH->magic = 0u;
    }

    const int r = Bno_Init();
    g_imu_ok = (r == 0) ? 1u : 0u;
    {
        static char d[400];
        imu_diag_text(r, d);
        say(d);
    }

    /* console RX (interrupt per byte, priority below everything else) */
    HAL_NVIC_SetPriority(USART2_IRQn, 5, 0);
    HAL_NVIC_EnableIRQ(USART2_IRQn);
    (void)HAL_UART_Receive_IT(&huart2, &s_rx_byte, 1u);

    strcpy(m, "stage2: legs ");
    strcat(m, g_legs_ok ? "ok" : "MISSING");
    strcat(m, ", imu ");
    strcat(m, g_imu_ok ? (Bno_Address() == 0x4Bu ? "0x4B" : "0x4A") : "FAIL");
    strcat(m, ", mount ");
    strcat(m, g_mount_ok ? "cal" : "NOT CAL");
    strcat(m, ", dir ");
    strcat(m, g_dir_ok ? "cal" : "NOT CAL");
    if (g_vboot_dv) {
        char v[16];
        int k = 0;
        const int a = g_vboot_dv / 10, b = g_vboot_dv % 10, c = g_vmin_dv / 10, e = g_vmin_dv % 10;
        strcat(m, ", supply ");
        v[k++] = (char)(a >= 10 ? '0' + a / 10 : ' '); v[k++] = (char)('0' + a % 10); v[k++] = '.'; v[k++] = (char)('0' + b);
        v[k++] = 'V'; v[k++] = '>'; v[k++] = (char)(c >= 10 ? '0' + c / 10 : ' '); v[k++] = (char)('0' + c % 10);
        v[k++] = '.'; v[k++] = (char)('0' + e); v[k] = 0;
        strcat(m, v[0] == ' ' ? v + 1 : v);
    }
    strcat(m, "  ('help')\r\n");
    say(m);
}

/* ---------------------------------------------------------------------------------------------- */
/* thread: console, calibration capture, telemetry                                                */
/* ---------------------------------------------------------------------------------------------- */
static uint8_t  cal_step;                 /* 0 idle, 1 level capture, 2 tilt capture */
static uint32_t cal_t0, cal_last_seq;
static uint8_t  cal_moved;
static float    cal_gyro_peak;           /* deg/s seen during the capture */
static float    cal_gyro_sum;
static uint32_t cal_gyro_over;
static float    cal_tol_dps = S2_CAL_GYRO_MAX_DPS;
static S2QuatAcc_t cal_acc;
static float    cal_q_level[4];
static uint8_t  cal_have_level;
static uint8_t  log_on;
static float    trim_sum[2];             /* 's2 trim' total since boot [deg], display only */
static uint32_t g_save_quiet_ms;         /* time of the last 's2 save' (IMU recovery after it is not reported) */
static uint32_t log_last;
static uint32_t log_ms = 50u;

static void tim2_mask(uint8_t on)
{
    if (on) { HAL_NVIC_DisableIRQ(TIM2_IRQn); } else { HAL_NVIC_EnableIRQ(TIM2_IRQn); }
}

static void print_stat(void)
{
    const BnoStats_t *b = Bno_Stats();
    const BusStats_t *s = Bus_Stats();
    vput("S2 "); vput(k_state_name[g_state]);
    vput(" fault="); vput(k_fault_name[g_fault]);
    vput(" level="); vput(g_level_on ? "on" : "off");
    vput(" mount="); vput(g_mount_ok ? "cal" : "-");
    vput(" dir="); vput_i(g_dir[0]); vput(","); vput_i(g_dir[1]); vput(","); vput_i(g_dir[2]); vput(g_dir_ok ? "" : "(default)");
    vput("\r\n tilt deg "); vput_f(t_tilt[0] * 57.29578f, 2); vput(" "); vput_f(t_tilt[1] * 57.29578f, 2);
    vput("  u deg "); vput_f(t_u[0] * 57.29578f, 2); vput(" "); vput_f(t_u[1] * 57.29578f, 2);
    vput("  yaw_par deg "); vput_f(t_yaw * 57.29578f, 2);
    vput("  steps "); vput_i(t_steps[0]); vput(" "); vput_i(t_steps[1]); vput(" "); vput_i(t_steps[2]);
    vput("  flags "); vput_i(t_flags);
    vput("\r\n supply at boot V "); vput_f(g_vboot_dv / 10.0f, 1); vput("  low-voltage fault below V "); vput_f(g_vmin_dv / 10.0f, 1);
    vput("\r\n limit-cycle resets "); vput_i((int32_t)g_osc_resets);
    vput("  imu gaps ridden out "); vput_i((int32_t)g_imu_drops); if (g_imu_wait) { vput(" (waiting for the IMU)"); }
    vput("\r\n gains kp "); vput_f(g_cfg.kp, 3); vput(" ki "); vput_f(g_cfg.ki, 2); vput(" kd "); vput_f(g_cfg.kd, 4);
    vput("\r\n imu ");
    vput(g_imu_ok ? "ok" : "NOT OK");
    vput(" i2c kHz "); vput_i((int32_t)(Bno_I2cSpeed() / 1000u));
    vput(" age ms "); vput_i((int32_t)t_imu_age_ms);
    vput(" grv "); vput_i((int32_t)b->grv); vput(" gyro "); vput_i((int32_t)b->gyro);
    vput(" i2c_err "); vput_i((int32_t)b->i2c_err); vput(" restarts "); vput_i((int32_t)b->restarts);
    vput(" recoveries "); vput_i((int32_t)b->recoveries); vput(" (fail "); vput_i((int32_t)b->recover_fail);
    vput(", hub resets "); vput_i((int32_t)b->hub_resets); vput(", storms "); vput_i((int32_t)b->storms); vput(")");
    vput("\r\n bus frames "); vput_i((int32_t)s->frames); vput(" busy_skip "); vput_i((int32_t)s->skipped_busy);
    vput(" reads "); vput_i((int32_t)s->reads); vput(" ok "); vput_i((int32_t)s->read_ok); vput(" fail "); vput_i((int32_t)s->read_fail);
    const float cyc_us = (float)(SystemCoreClock / 1000000u);
    vput("\r\n isr us max "); vput_f((float)g_isr_max / cyc_us, 1); vput(" avg "); vput_f((float)g_isr_avg / cyc_us, 1);
    vput(" (tick 2000)\r\n");
    for (int i = 0; i < 3; i++) {
        vput(" ID"); vput_i(k_ids[i]); vput(" pos "); vput_i(g_leg[i].pos); vput(" load% "); vput_f(g_leg[i].load / 10.0f, 1);
        vput(" V "); vput_f(g_leg[i].volt_dv / 10.0f, 1); vput(" C "); vput_i(g_leg[i].temp);
        vput(" st "); vput_i(g_leg[i].status); vput(" err "); vput_i(g_leg[i].err); vput("\r\n");
    }
}

/* raw IMU check (works without the legs): chip attitude, gyro, sample age and rate */
static uint8_t  imu_watch;
static uint32_t imu_watch_last, imu_watch_grv;

static void print_imu(void)
{
    BnoSample_t s;
    if (!g_imu_ok || !Bno_Latest(&s)) {
        vput("imu: no data (init failed or no report yet)\r\n");
        return;
    }
    float R[3][3];
    S2_QuatToR(s.q, R);
    const float sp = (R[2][0] > 1.0f) ? 1.0f : ((R[2][0] < -1.0f) ? -1.0f : R[2][0]);
    const int32_t dcyc = (int32_t)(DWT->CYCCNT - s.t_cyc);    /* s copied before "now": >= 0 */
    const float age = (float)(dcyc > 0 ? dcyc : 0) / (float)(SystemCoreClock / 1000u);
    const BnoStats_t *b = Bno_Stats();
    const uint32_t now = HAL_GetTick();
    vput("imu chip roll "); vput_f(atan2f(R[2][1], R[2][2]) * 57.29578f, 2);
    vput(" pitch "); vput_f(-asinf(sp) * 57.29578f, 2);
    vput(" | q "); vput_f(s.q[0], 4); vput(" "); vput_f(s.q[1], 4); vput(" "); vput_f(s.q[2], 4); vput(" "); vput_f(s.q[3], 4);
    vput(" | gyro dps "); vput_f(s.gyro[0] * 57.29578f, 1); vput(" "); vput_f(s.gyro[1] * 57.29578f, 1); vput(" "); vput_f(s.gyro[2] * 57.29578f, 1);
    vput(" | age ms "); vput_f(age, 1);
    if (imu_watch_last && now > imu_watch_last) {
        vput(" | rate Hz "); vput_i((int32_t)((b->grv - imu_watch_grv) * 1000u / (now - imu_watch_last)));
    }
    vput(" | i2c_err "); vput_i((int32_t)b->i2c_err);
    vput("\r\n");
    imu_watch_last = now;
    imu_watch_grv = b->grv;
}

/* ---- bus commissioning (thread mode, TIM2 masked: the 500 Hz frames stop for a few ms) ---------- */
static uint8_t bus_pause(void)
{
    HAL_NVIC_DisableIRQ(TIM2_IRQn);
    const uint32_t t0 = HAL_GetTick();
    while (STS_HUART.gState != HAL_UART_STATE_READY) {      /* let the last DMA frame finish */
        if ((HAL_GetTick() - t0) > 20u) {
            HAL_NVIC_EnableIRQ(TIM2_IRQn);
            return 0u;
        }
    }
    (void)HAL_UART_AbortReceive(&STS_HUART);
    return 1u;
}

static void cmd_scan(void)
{
    if (!bus_pause()) { vput("bus busy\r\n"); return; }
    uint8_t found = 0u;
    vput("scan ID 0..20:");
    for (uint8_t id = 0u; id <= 20u; id++) {
        uint8_t d[2];
        if (STS_ReadBlocking(id, STS_ADDR_PRESENT_POS, 2u, d)) {
            vput(" ID"); vput_i(id); vput("(pos "); vput_i((int32_t)(d[0] | (d[1] << 8))); vput(")");
            found++;
        }
    }
    HAL_NVIC_EnableIRQ(TIM2_IRQn);
    vput(found ? "\r\n" : " none\r\n");
    vput("note: several servos with the SAME ID answer on top of each other -> missing or garbled here\r\n");
}

static void cmd_setid(uint8_t old_id, uint8_t new_id)
{
    if (new_id < 3u || new_id > 5u) { vput("new ID must be 3, 4 or 5 (1, 2 are Stage 1)\r\n"); return; }
    if (old_id == new_id || old_id > 253u) { vput("setid <old> <new>\r\n"); return; }
    if (g_state != S2S_OFF) { vput("only while Stage 2 is OFF (legs limp)\r\n"); return; }
    if (!bus_pause()) { vput("bus busy\r\n"); return; }
    uint8_t d[2];
    if (STS_ReadBlocking(new_id, STS_ADDR_PRESENT_POS, 2u, d)) {
        HAL_NVIC_EnableIRQ(TIM2_IRQn);
        vput("ID"); vput_i(new_id); vput(" already on the bus: refusing (would make two servos share an ID)\r\n");
        return;
    }
    if (!STS_ReadBlocking(old_id, STS_ADDR_PRESENT_POS, 2u, d)) {
        HAL_NVIC_EnableIRQ(TIM2_IRQn);
        vput("no answer from ID"); vput_i(old_id); vput(" (or several servos with that ID: connect only one)\r\n");
        return;
    }
    (void)STS_WriteByteBlocking(old_id, STS_ADDR_TORQUE_ENABLE, 0u);
    HAL_Delay(5);
    const HAL_StatusTypeDef st = STS_Assign_ID(old_id, new_id);     /* unlock EEPROM, write ID, lock */
    uint8_t ok = 0u;
    for (int k = 0; k < 10 && !ok; k++) {                           /* the servo needs a moment after the EEPROM write */
        HAL_Delay(30);
        ok = STS_ReadBlocking(new_id, STS_ADDR_PRESENT_POS, 2u, d);
    }
    HAL_NVIC_EnableIRQ(TIM2_IRQn);
    if (st == HAL_OK && ok) {
        vput("ID"); vput_i(old_id); vput(" -> ID"); vput_i(new_id); vput(" done (pos "); vput_i((int32_t)(d[0] | (d[1] << 8)));
        vput("). Label it, connect the next servo.\r\n");
    } else {
        vput("setid FAILED (write ");
        vput(st == HAL_OK ? "ok" : "error");
        vput(", answer as new ID ");
        vput(ok ? "yes" : "no");
        vput(")\r\n");
    }
}

/* Feetech mid-position calibration: WRITE 128 to address 40 -> the present position becomes 2048
   (offset stored in the servo's EEPROM). Crank held horizontal by hand, Stage 2 OFF (limp). */
static void cmd_center(uint8_t id)
{
    if (id < 3u || id > 5u) { vput("center 3|4|5 (Stage 1 uses web 'Set home')\r\n"); return; }
    if (g_state != S2S_OFF) { vput("only while Stage 2 is OFF (legs limp): 's2 stop' first\r\n"); return; }
    if (!bus_pause()) { vput("bus busy\r\n"); return; }
    uint8_t d[2];
    if (!STS_ReadBlocking(id, STS_ADDR_PRESENT_POS, 2u, d)) {
        HAL_NVIC_EnableIRQ(TIM2_IRQn);
        vput("no answer from ID"); vput_i(id); vput("\r\n");
        return;
    }
    const int32_t before = (int32_t)(d[0] | (d[1] << 8));
    (void)STS_WriteByteBlocking(id, STS_ADDR_TORQUE_ENABLE, STS_TORQUE_CALIB_MID);
    uint8_t ok = 0u;
    HAL_Delay(300);                                   /* the servo is silent while it stores the offset */
    for (int k = 0; k < 20 && !ok; k++) {
        HAL_Delay(50);
        ok = STS_ReadBlocking(id, STS_ADDR_PRESENT_POS, 2u, d);
    }
    (void)STS_WriteByteBlocking(id, STS_ADDR_TORQUE_ENABLE, 0u);   /* stay limp */
    HAL_NVIC_EnableIRQ(TIM2_IRQn);
    const int32_t after = (int32_t)(d[0] | (d[1] << 8));
    vput("ID"); vput_i(id); vput(" center: pos "); vput_i(before); vput(" -> ");
    if (ok) { vput_i(after); } else { vput("no answer"); }
    vput((ok && after > 2038 && after < 2058) ? "  OK (crank horizontal = 2048)\r\n" : "  CHECK: expected ~2048\r\n");
}

static void cmd_help(void)
{
    vput("Stage 2 console:\r\n"
         " s2 stat                 state, tilt, command, IMU / bus / ISR timing, leg status\r\n"
         " s2 scan                 which servo IDs answer on the bus (0..20)\r\n"
         " s2 setid <old> <new>    change a servo ID to 3/4/5 (connect ONLY that servo; Stage 2 OFF)\r\n"
         " s2 center 3|4|5         hold that crank horizontal, Stage 2 OFF: present position becomes 2048\r\n"
         " s2 imu [on|off]         raw IMU (chip roll/pitch, quaternion, gyro, age, rate); on = 5 Hz\r\n"
         " s2 imu init             retry the BNO085 init and print the wiring diagnosis\r\n"
         " s2 i2c 100|400          IMU I2C clock in kHz (100 for long / noisy wiring), then 's2 imu init'\r\n"
         " s2 level on|off         levelling (off = hold neutral)\r\n"
         " s2 stop | s2 start      ramp to neutral + torque off + level off | recover (goal = present, torque on)\r\n"
         " s2 dirtest 3|4|5        that leg +50 steps for 3 s (levelling off): does the crank TIP go UP?\r\n"
         " s2 dir a b c            directions of ID3 ID4 ID5 (+1 if the tip went up, else -1)\r\n"
         " s2 cal level            1) base on a level table, do not touch (2 s)\r\n"
         " s2 cal tilt             2) hold the handles, ID3 side lifted ~10 deg, still (2 s)\r\n"
         " s2 trim id 3|4|5 <deg>  in RUN: raise (+) / lower (-) that leg's side of the level reference\r\n"
         " s2 trim <roll> <pitch>  same, in platform roll/pitch [deg]\r\n"
         " s2 cal yaw <deg>        rotate the mount x/y about z (autotune measures this)\r\n"
         " s2 cal tol <dps>        motion limit during capture (default 15 deg/s = hand-held OK; 5 = strict)\r\n"
         " s2 gains kp ki kd       leveller gains\r\n"
         " s2 vmin <V>             low-voltage fault threshold (default 80 % of the supply at boot)\r\n"
         " s2 save                 store mount/dir/gains in flash (servos hold ~2 s)\r\n"
         " s2 step r|p <deg> [ms]  step test in RUN: reference 0 -> deg -> 0, prints a 250 Hz CSV (autotune)\r\n"
         " s2 log on|fast|off      20 Hz (fast = 100 Hz) CSV: ms,roll,pitch,u_r,u_p,s3,s4,s5,imu_age,flags\r\n");
}

static float parse_f(const char *s, uint8_t *ok)
{
    float v = 0.0f, frac = 0.0f, sc = 1.0f;
    int neg = 0, dot = 0, any = 0;
    if (*s == '-') { neg = 1; s++; } else if (*s == '+') { s++; }
    for (; *s; s++) {
        if (*s >= '0' && *s <= '9') {
            any = 1;
            if (dot) { sc *= 0.1f; frac += (float)(*s - '0') * sc; } else { v = v * 10.0f + (float)(*s - '0'); }
        } else if (*s == '.' && !dot) {
            dot = 1;
        } else {
            *ok = 0;
            return 0.0f;
        }
    }
    if (!any) { *ok = 0; }
    v += frac;
    return neg ? -v : v;
}

static void run_command(char *line)
{
    char *tok[6];
    int n = 0;
    for (char *p = line; *p && n < 6;) {
        while (*p == ' ') { *p++ = 0; }
        if (!*p) { break; }
        tok[n++] = p;
        while (*p && *p != ' ') { p++; }
    }
    if (n == 0) { return; }
    if (!strcmp(tok[0], "help")) { cmd_help(); return; }
    if (strcmp(tok[0], "s2")) { vput("? 'help'\r\n"); return; }
    if (n == 1 || !strcmp(tok[1], "stat")) { print_stat(); return; }
    if (!strcmp(tok[1], "scan")) { cmd_scan(); return; }
    if (!strcmp(tok[1], "vmin") && n == 3) {
        uint8_t ok = 1u;
        const float v = parse_f(tok[2], &ok);
        if (!ok || v < 5.0f || v > 14.0f) { vput("vmin 5.0..14.0 (volts)\r\n"); return; }
        g_vmin_dv = (uint8_t)(v * 10.0f + 0.5f);
        vput("low-voltage fault below "); vput_f(g_vmin_dv / 10.0f, 1); vput(" V (until reset)\r\n");
        return;
    }
    if (!strcmp(tok[1], "center") && n == 3) {
        const int id = tok[2][0] - '0';
        if (tok[2][1] || id < 3 || id > 5) { vput("center 3|4|5\r\n"); return; }
        cmd_center((uint8_t)id);
        return;
    }
    if (!strcmp(tok[1], "setid")) {
        uint8_t ok = (n == 4) ? 1u : 0u;
        const float o = ok ? parse_f(tok[2], &ok) : 0.0f, w = ok ? parse_f(tok[3], &ok) : 0.0f;
        if (!ok || o < 0.0f || o > 253.0f || w < 0.0f || w > 253.0f) { vput("setid <old> <new>\r\n"); return; }
        cmd_setid((uint8_t)o, (uint8_t)w);
        return;
    }
    if (!strcmp(tok[1], "i2c") && n == 3) {
        const int k = (!strcmp(tok[2], "100")) ? 100 : ((!strcmp(tok[2], "400")) ? 400 : 0);
        if (!k) { vput("i2c 100|400 (kHz)\r\n"); return; }
        Bno_SetI2cSpeed((uint32_t)k * 1000u);
        vput("I2C "); vput_i(k); vput(" kHz on the next 's2 imu init' (until reset)\r\n");
        return;
    }
    if (!strcmp(tok[1], "imu") && n == 3 && !strcmp(tok[2], "init")) {
        if (g_state == S2S_RUN) { vput("'s2 level off' first\r\n"); return; }
        vput("imu re-init (~1.5 s)...\r\n");
        while (s_tx_head != s_tx_tail) { vcp_pump(); }
        g_imu_ok = 0u;
        const int r = Bno_Init();
        g_imu_ok = (r == 0) ? 1u : 0u;
        static char d[400];
        imu_diag_text(r, d);
        vput(d);
        return;
    }
    if (!strcmp(tok[1], "imu")) {
        imu_watch = (n == 3 && !strcmp(tok[2], "on")) ? 1u : 0u;
        imu_watch_last = 0u;
        print_imu();
        return;
    }

    if (!strcmp(tok[1], "level") && n == 3) {
        g_level_on = !strcmp(tok[2], "on") ? 1u : 0u;
        vput(g_level_on ? "level on" : "level off (neutral)");
        if (g_level_on && !(g_mount_ok && g_dir_ok && g_imu_ok)) { vput(" - waiting for calibration / IMU"); }
        vput("\r\n");
    } else if (!strcmp(tok[1], "stop")) {
        req_stop = 1u;
        g_level_on = 0u;                  /* the next 's2 start' holds neutral until 's2 level on' */
        vput("ramp to neutral, torque off (level off)\r\n");
    } else if (!strcmp(tok[1], "start")) {
        if (g_state != S2S_OFF) { vput("only from OFF\r\n"); return; }
        req_start = 1u;
        vput("recover: goal = present, torque on, ramp to neutral\r\n");
    } else if (!strcmp(tok[1], "dirtest") && n == 3) {
        const int id = tok[2][0] - '0';
        if (id < 3 || id > 5 || tok[2][1]) { vput("dirtest 3|4|5\r\n"); return; }
        g_level_on = 0u;
        if (g_state != S2S_NEUTRAL && g_state != S2S_RUN && g_state != S2S_RAMP_IN) { vput("legs not holding\r\n"); return; }
        req_dirtest = (uint8_t)(id - 3);
        vput("ID"); vput_i(id); vput(" +50 steps for 3 s: tip UP -> +1, DOWN -> -1. Then 's2 dir a b c'\r\n");
    } else if (!strcmp(tok[1], "dir") && n == 5) {
        int8_t d[3];
        for (int i = 0; i < 3; i++) {
            if (!strcmp(tok[2 + i], "1") || !strcmp(tok[2 + i], "+1")) { d[i] = 1; }
            else if (!strcmp(tok[2 + i], "-1")) { d[i] = -1; }
            else { vput("dir: +1 or -1 each\r\n"); return; }
        }
        g_level_on = 0u;
        tim2_mask(1);
        for (int i = 0; i < 3; i++) { g_dir[i] = d[i]; }
        g_dir_ok = 1u;
        tim2_mask(0);
        vput("dir set (level off). 's2 save' to keep, 's2 level on' to run\r\n");
    } else if (!strcmp(tok[1], "cal") && n == 4 && !strcmp(tok[2], "tol")) {
        uint8_t ok = 1u;
        const float v = parse_f(tok[3], &ok);
        if (!ok || v < 0.5f || v > 60.0f) { vput("cal tol 0.5..60 (deg/s)\r\n"); return; }
        cal_tol_dps = v;
        vput("calibration motion limit "); vput_f(v, 1); vput(" deg/s (until reset; default 15, strict 5)\r\n");
    } else if (!strcmp(tok[1], "trim") && (n == 4 || n == 5)) {
        /* s2 trim <roll> <pitch>    |    s2 trim id <3|4|5> <deg>  (+ raises that leg's side) */
        uint8_t ok = 1u;
        float dr, dp;
        if (n == 5 && !strcmp(tok[2], "id")) {
            const int id = tok[3][0] - '0';
            const float d = parse_f(tok[4], &ok);
            if (id < 3 || id > 5 || tok[3][1] || !ok || d < -5.0f || d > 5.0f) { vput("trim id 3|4|5 <deg -5..5>\r\n"); return; }
            static const float bx[3] = { 0.0f, -0.8660254f, 0.8660254f }, by[3] = { 1.0f, -0.5f, -0.5f };
            dr = d * by[id - 3];          /* raising the side at (bx, by): turn about (by, -bx) */
            dp = -d * bx[id - 3];
        } else if (n == 4) {
            dr = parse_f(tok[2], &ok);
            dp = parse_f(tok[3], &ok);
            if (!ok || dr < -5.0f || dr > 5.0f || dp < -5.0f || dp > 5.0f) { vput("trim <roll> <pitch> (deg, -5..5)\r\n"); return; }
        } else {
            vput("trim <roll> <pitch> | trim id 3|4|5 <deg>\r\n");
            return;
        }
        if (!g_mount_ok) { vput("no mount calibration yet\r\n"); return; }
        S2Mount_t m = g_mount;
        S2_MountTrim(&m, dr * 0.01745329f, dp * 0.01745329f);
        tim2_mask(1);
        g_mount = m;
        g_ctrl.primed = 0u;
        tim2_mask(0);
        trim_sum[0] += dr;
        trim_sum[1] += dp;
        vput("level reference moved by roll "); vput_f(dr, 2); vput(" pitch "); vput_f(dp, 2);
        vput(" deg (since boot "); vput_f(trim_sum[0], 2); vput(" "); vput_f(trim_sum[1], 2); vput("). 's2 save' to keep\r\n");
    } else if (!strcmp(tok[1], "cal") && n == 4 && !strcmp(tok[2], "yaw")) {
        uint8_t ok = 1u;
        const float d = parse_f(tok[3], &ok);
        if (!ok || d < -90.0f || d > 90.0f) { vput("cal yaw <deg -90..90>\r\n"); return; }
        if (!g_mount_ok) { vput("no mount calibration yet\r\n"); return; }
        S2Mount_t m = g_mount;
        S2_MountYaw(&m, d * 0.01745329f);
        tim2_mask(1);
        g_mount = m;
        g_ctrl.primed = 0u;               /* the error frame moved: no derivative kick */
        tim2_mask(0);
        vput("mount yaw trimmed by "); vput_f(d, 1); vput(" deg ('s2 save' to keep)\r\n");
    } else if (!strcmp(tok[1], "cal") && n == 3) {
        if (!g_imu_ok) { vput("no IMU\r\n"); return; }
        if (g_state == S2S_OFF || g_state == S2S_ESTOP || g_state == S2S_RECOVER) {
            vput("legs not holding ('s2 start')\r\n");
            return;
        }
        if (!strcmp(tok[2], "level")) {
            g_level_on = 0u;
            cal_step = 1u;
        } else if (!strcmp(tok[2], "tilt")) {
            if (!cal_have_level) { vput("run 's2 cal level' first\r\n"); return; }
            cal_step = 2u;
        } else {
            vput("cal level | cal tilt\r\n");
            return;
        }
        S2_QuatAccReset(&cal_acc);
        cal_t0 = HAL_GetTick();
        cal_moved = 0u;
        cal_gyro_peak = 0.0f;
        cal_gyro_sum = 0.0f;
        cal_gyro_over = 0u;
        cal_last_seq = 0u;
        vput("capturing 2 s, hold still...\r\n");
    } else if (!strcmp(tok[1], "gains") && n == 5) {
        uint8_t ok = 1u;
        const float kp = parse_f(tok[2], &ok), ki = parse_f(tok[3], &ok), kd = parse_f(tok[4], &ok);
        if (!ok || kp < 0.0f || kp > 10.0f || ki < 0.0f || ki > 500.0f || kd < 0.0f || kd > 1.0f) {
            vput("gains kp(0..10) ki(0..500) kd(0..1)\r\n");
            return;
        }
        tim2_mask(1);
        g_cfg.kp = kp; g_cfg.ki = ki; g_cfg.kd = kd;
        tim2_mask(0);
        vput("gains set\r\n");
    } else if (!strcmp(tok[1], "save")) {
        if (g_state == S2S_RUN || g_state == S2S_RAMP_IN || g_state == S2S_RAMP_OUT || g_state == S2S_RECOVER) {
            vput("'s2 level off' and wait for NEUTRAL first\r\n");
            return;
        }
        vput("saving (servos hold ~2 s)...\r\n");
        while (s_tx_head != s_tx_tail) { vcp_pump(); }
        const int r = save_record();
        g_save_quiet_ms = HAL_GetTick();
        vput(r == 0 ? "saved\r\n" : (r == -1 ? "FAILED: image reaches sector 7\r\n" : "FAILED: flash error\r\n"));
    } else if (!strcmp(tok[1], "step") && (n == 4 || n == 5)) {
        uint8_t ok = (tok[2][0] == 'r' || tok[2][0] == 'p') && !tok[2][1];
        const float deg = ok ? parse_f(tok[3], &ok) : 0.0f;
        const float ms = (ok && n == 5) ? parse_f(tok[4], &ok) : 1200.0f;
        if (!ok || deg < -8.0f || deg > 8.0f || (deg > -0.5f && deg < 0.5f) || ms < 300.0f || ms > 1800.0f) {
            vput("step r|p <deg 0.5..8> [hold_ms 300..1800]\r\n");
            return;
        }
        if (g_state != S2S_RUN) { vput("STEP refused: not in RUN ('s2 level on')\r\n"); return; }
        if (st_state != 0u) { vput("STEP refused: busy\r\n"); return; }
        tim2_mask(1);
        st_axis = (tok[2][0] == 'r') ? 0u : 1u;
        st_amp = deg * 0.01745329f;
        st_pre = 50u;                                   /* 0.2 s at 0 */
        st_hold = (uint16_t)(ms / 4.0f);                /* reference held, then back to 0 for as long */
        st_k = 0u;
        st_n = 0u;
        st_state = 1u;
        tim2_mask(0);
    } else if (!strcmp(tok[1], "log") && n == 3) {
        log_on = !strcmp(tok[2], "on") ? 1u : 0u;
        log_ms = 50u;
        if (!strcmp(tok[2], "fast")) { log_on = 1u; log_ms = 10u; }   /* 100 Hz for the recorder */
    } else {
        vput("? 'help'\r\n");
    }
}

static uint32_t vcp_free(void)
{
    return (s_tx_tail + VCP_TX_SIZE - s_tx_head - 1u) % VCP_TX_SIZE;
}

/* 's2 step' result: header, one CSV line per 4 ms sample, end marker (only as fast as the ring drains) */
static void step_dump_poll(void)
{
    static uint8_t dumping;
    static uint16_t d;
    if (!dumping) {
        if (st_state != 2u && st_state != 3u) {
            return;
        }
        if (vcp_free() < 200u) {
            return;
        }
        dumping = 1u;
        d = 0u;
        vput("STEP BEGIN axis="); vput(st_axis ? "p" : "r");
        vput(" amp_cdeg="); vput_i((int32_t)lroundf(st_amp * 5729.578f));
        vput(" pre="); vput_i(st_pre); vput(" hold="); vput_i(st_hold); vput(" n="); vput_i(st_n);
        vput(" status="); vput(st_state == 2u ? "ok" : "abort");
        vput(" kp="); vput_f(g_cfg.kp, 3); vput(" ki="); vput_f(g_cfg.ki, 2); vput(" kd="); vput_f(g_cfg.kd, 4);
        vput("\r\n");
    }
    while (d < st_n && vcp_free() > 64u) {
        vput("D,"); vput_i(st_buf[d][0]); vput(","); vput_i(st_buf[d][1]); vput(",");
        vput_i(st_buf[d][2]); vput(","); vput_i(st_buf[d][3]); vput("\r\n");
        d++;
    }
    if (d >= st_n && vcp_free() > 32u) {
        vput("STEP END\r\n");
        dumping = 0u;
        st_state = 0u;
    }
}

static void cal_poll(void)
{
    if (!cal_step) {
        return;
    }
    if (g_state != S2S_NEUTRAL) {
        cal_t0 = HAL_GetTick();           /* capture starts once the legs hold neutral */
        S2_QuatAccReset(&cal_acc);
        cal_moved = 0u;
        cal_gyro_peak = 0.0f;
        cal_gyro_sum = 0.0f;
        cal_gyro_over = 0u;
        cal_gyro_sum = 0.0f;
        cal_gyro_over = 0u;
        if (g_state == S2S_OFF || g_state == S2S_ESTOP) {
            cal_step = 0u;
            vput("calibration aborted: legs not holding\r\n");
        }
        return;
    }
    BnoSample_t s;
    if (Bno_Latest(&s) && s.seq != cal_last_seq) {
        cal_last_seq = s.seq;
        S2_QuatAccAdd(&cal_acc, s.q);
        const float g = sqrtf(s.gyro[0] * s.gyro[0] + s.gyro[1] * s.gyro[1] + s.gyro[2] * s.gyro[2]) * 57.29578f;
        if (g > cal_gyro_peak) { cal_gyro_peak = g; }
        cal_gyro_sum += g;
        if (g > cal_tol_dps) { cal_gyro_over++; }
    }
    if ((HAL_GetTick() - cal_t0) < S2_CAL_MS) {
        return;
    }
    const uint8_t step = cal_step;
    cal_step = 0u;
    float q[4];
    if (cal_acc.n < 100u || S2_QuatAccMean(&cal_acc, q) != 0) {
        vput("capture failed: "); vput_i((int32_t)cal_acc.n); vput(" IMU samples in 2 s (need >= 100; 's2 imu' rate?)\r\n");
        return;
    }
    const float g_mean = cal_gyro_sum / (float)cal_acc.n;
    cal_moved = (g_mean > cal_tol_dps || cal_gyro_over * 100u > cal_acc.n * S2_CAL_OVER_PCT) ? 1u : 0u;
    if (cal_moved) {
        vput("moved during capture: gyro mean "); vput_f(g_mean, 1); vput(" deg/s, "); vput_i((int32_t)(cal_gyro_over * 100u / cal_acc.n));
        vput("% of samples > "); vput_f(cal_tol_dps, 1); vput(" (peak "); vput_f(cal_gyro_peak, 1);
        vput(", samples "); vput_i((int32_t)cal_acc.n); vput("). Hold still and repeat, or 's2 cal tol <dps>'\r\n");
        return;
    }
    if (step == 1u) {
        memcpy(cal_q_level, q, sizeof(q));
        cal_have_level = 1u;
        vput("level captured ("); vput_i((int32_t)cal_acc.n); vput(" samples, gyro mean "); vput_f(g_mean, 1); vput(" peak "); vput_f(cal_gyro_peak, 1); vput(" deg/s). Now lift the ID3 side ~10 deg: 's2 cal tilt'\r\n");
        return;
    }
    S2Mount_t m;
    float tilt_deg = 0.0f;
    const int r = S2_MountCalibrate(cal_q_level, q, &m, &tilt_deg);
    if (r == -1) { vput("tilt only "); vput_f(tilt_deg, 1); vput(" deg (need >= 5)\r\n"); return; }
    float r1, p1, r2, p2;
    S2_PlatformTilt(&m, cal_q_level, &r1, &p1);
    S2_PlatformTilt(&m, q, &r2, &p2);
    tim2_mask(1);
    g_mount = m;
    g_mount_ok = 1u;
    tim2_mask(0);
    vput("mount set: level -> roll "); vput_f(r1 * 57.29578f, 2); vput(" pitch "); vput_f(p1 * 57.29578f, 2);
    vput(" | tilted -> roll "); vput_f(r2 * 57.29578f, 2); vput(" pitch "); vput_f(p2 * 57.29578f, 2);
    vput(" (expect +"); vput_f(tilt_deg, 1); vput(", 0). 's2 save' to keep, 's2 level on' to run\r\n");
}

void Stage2_Poll(void)
{
    g_thread_hb++;
    g_where = 1u;
    Bno_Poll();
    g_where = 2u;

    while (s_rx_tail != s_rx_head) {
        const char c = (char)s_rx_ring[s_rx_tail];
        s_rx_tail = (uint8_t)((s_rx_tail + 1u) % sizeof(s_rx_ring));
        if (c == '\r' || c == '\n') {
            if (s_line_n) {
                s_line[s_line_n] = 0;
                vput("\r\n");
                g_where = 3u;
                run_command(s_line);
                g_where = 2u;
                s_line_n = 0u;
            }
        } else if (c == 0x08 || c == 0x7F) {
            if (s_line_n) { s_line_n--; }             /* backspace */
        } else if (c >= 0x20 && c <= 0x7E && s_line_n < sizeof(s_line) - 1u) {
            s_line[s_line_n++] = c;                  /* printable only: line noise at reset/port open is dropped */
        }
    }
    if (huart2.RxState == HAL_UART_STATE_READY) {
        (void)HAL_UART_Receive_IT(&huart2, &s_rx_byte, 1u);   /* re-arm after an error */
    }

    imu_init_poll();

    /* IMU missing (failed at boot, e.g. a loose contact or a slow power-up): retry every 3 s */
    {
        static uint32_t imu_retry_last = 0u;
        if (!g_imu_ok && g_state != S2S_RUN && (HAL_GetTick() - imu_retry_last) >= 3000u) {
            imu_retry_last = HAL_GetTick();
            g_where = 7u;
            const int r = Bno_Init();
            if (r == 0) {
                g_imu_ok = 1u;
                vput("[s2] imu: ok after retry (0x");
                vput(Bno_Address() == 0x4Bu ? "4B" : "4A");
                vput(")\r\n");
            }
        }
    }
    g_where = 4u;
    cal_poll();
    step_dump_poll();
    g_where = 5u;

    if (imu_watch && (HAL_GetTick() - imu_watch_last) >= 200u) {
        print_imu();
    }

    if (log_on && (HAL_GetTick() - log_last) >= log_ms) {
        log_last = HAL_GetTick();
        vput_i((int32_t)log_last); vput(",");
        vput_f(t_tilt[0] * 57.29578f, 3); vput(","); vput_f(t_tilt[1] * 57.29578f, 3); vput(",");
        vput_f(t_u[0] * 57.29578f, 3); vput(","); vput_f(t_u[1] * 57.29578f, 3); vput(",");
        vput_i(t_steps[0]); vput(","); vput_i(t_steps[1]); vput(","); vput_i(t_steps[2]); vput(",");
        vput_i((int32_t)t_imu_age_ms); vput(","); vput_i(t_flags); vput("\r\n");
    }

    {
        static uint32_t seen_rec = 0u, seen_fail = 0u;
        const BnoStats_t *b = Bno_Stats();
        if (b->recoveries != seen_rec && g_save_quiet_ms && (HAL_GetTick() - g_save_quiet_ms) < 3000u) {
            seen_rec = b->recoveries;     /* expected after the flash erase in 's2 save' */
        }
        if (b->recoveries != seen_rec) {
            seen_rec = b->recoveries;
            vput("[s2] imu recovered automatically (#"); vput_i((int32_t)seen_rec);
            if (b->last_reason == 3u) {
                vput(", reason: I2C interrupt storm cut off");
            } else {
                vput(b->last_reason == 1u ? ", reason: i2c errors in a row " : ", reason: no data for ");
                if (b->last_reason == 1u) { vput_i((int32_t)b->last_err_run); } else { vput_i((int32_t)b->last_age_ms); vput(" ms"); }
            }
            vput(" | i2c_err "); vput_i((int32_t)b->i2c_err); vput(" grv "); vput_i((int32_t)b->grv);
            vput(" hub resets "); vput_i((int32_t)b->hub_resets); vput(")\r\n");
        }
        if (b->recover_fail != seen_fail) {
            seen_fail = b->recover_fail;
            vput("[s2] imu recovery FAILED (#"); vput_i((int32_t)seen_fail); vput("), retrying every 1 s\r\n");
        }
    }
    {
        static uint32_t seen_osc = 0u;
        if (g_osc_resets != seen_osc) {
            seen_osc = g_osc_resets;
            vput("[s2] limit cycle (command reversing at the +-20 deg limit): controller reset, back to neutral (#");
            vput_i((int32_t)seen_osc);
            vput(")\r\n");
        }
    }
    static uint8_t last_state = 0xFFu, last_fault = 0xFFu;
    if (g_state != last_state || g_fault != last_fault) {
        last_state = (uint8_t)g_state;
        last_fault = g_fault;
        vput("[s2] "); vput(k_state_name[g_state]);
        if (g_fault) { vput(" fault: "); vput(k_fault_name[g_fault]); }
        if (g_fault && g_fault_id) {
            const LegStatus_t *L = &g_fault_leg;
            vput(" | ID"); vput_i(g_fault_id); vput(" pos "); vput_i(L->pos); vput(" load% "); vput_f(L->load / 10.0f, 1);
            vput(" V "); vput_f(L->volt_dv / 10.0f, 1); vput(" C "); vput_i(L->temp);
            vput(" st 0x"); { const char hx[] = "0123456789ABCDEF"; char h[3] = { hx[L->status >> 4], hx[L->status & 15u], 0 }; vput(h); }
            vput(" err 0x"); { const char hx[] = "0123456789ABCDEF"; char h[3] = { hx[L->err >> 4], hx[L->err & 15u], 0 }; vput(h); }
        }
        vput("\r\n");
    }
    g_where = 6u;
    vcp_pump();
    g_where = 0u;                        /* back in main(): Protocol_Poll / Estop / Status / Led */
}
#endif /* LOS_STAGE2 && !LOS_HOST_TEST && !LOS_SYSID */
