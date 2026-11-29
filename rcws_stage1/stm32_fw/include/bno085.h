/**
 * bno085.h — BNO085 (SH-2 over SHTP) on I2C1, Stage 2 levelling IMU. Wiring: docs/PINMAP.md,
 * constants: stage2_pins.h (PB8 SCL, PB9 SDA, PB4 INT -> EXTI4, PB5 RST).
 *
 * Reports: Game Rotation Vector (0x08, no magnetometer: servo magnets nearby) + calibrated gyro
 * (0x02), both at BNO_REPORT_US.
 *
 * Runtime (non-blocking, NVIC priority 4 = below TIM2 and the Pi link):
 *   INT low (EXTI4) -> I2C DMA read of the 4-byte SHTP header -> DMA read of the packet
 *   -> parse in the DMA-complete callback -> publish into a double buffer.
 *   TIM2 reads the latest sample with Bno_Latest() (never waits on I2C).
 * Init (blocking, thread mode, before TIM2 starts): bus recovery, hard reset via RST, drain the
 * start-up advertisement, enable the two reports, wait for the first Game RV.
 *
 * Define RCWS_HOST_TEST to build only the pure SHTP parser / command builder.
 */
#ifndef BNO085_H
#define BNO085_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define BNO_REPORT_US        5000u      /* 200 Hz Game RV + gyro */
#define BNO_RX_BUF           128u       /* larger packets (start-up advertisement) arrive as continuations */

#define BNO_ID_GYRO_CAL      0x02u
#define BNO_ID_GAME_RV       0x08u
#define BNO_CH_CONTROL       2u
#define BNO_CH_REPORTS       3u

typedef struct {
    float    q[4];          /* Game RV, (w, x, y, z) */
    float    gyro[3];       /* rad/s, sensor frame */
    uint32_t t_cyc;         /* DWT cycle counter when the Game RV packet was parsed */
    uint32_t seq;           /* +1 per published Game RV */
} BnoSample_t;

typedef struct {
    float   q[4];
    float   gyro[3];
    uint8_t got;            /* bit0 Game RV, bit1 gyro */
} BnoParse_t;

/** Pure: parse one SHTP packet (header included). Updates p->q / p->gyro; returns bits of new reports. */
uint8_t Bno_ParsePacket(const uint8_t *pkt, uint16_t n, BnoParse_t *p);

/** Pure: Set Feature command packet (SHTP header + 17 B) into buf[21]. Returns 21. */
uint8_t Bno_BuildSetFeature(uint8_t *buf, uint8_t seq, uint8_t report_id, uint32_t interval_us);

#if defined(RCWS_STAGE2) && !defined(RCWS_HOST_TEST)
typedef struct {
    uint32_t packets, grv, gyro, i2c_err, restarts, cont_skipped;
    uint32_t recoveries, recover_fail, hub_resets;   /* automatic re-inits (Bno_Poll); hub 'reset complete' seen */
    uint32_t last_reason;                            /* 1 = I2C errors in a row, 2 = no Game RV > 100 ms, 3 = IRQ storm */
    uint32_t storms;                                 /* interrupt storms cut off by Bno_StormCheck */
    uint32_t last_age_ms, last_err_run;
} BnoStats_t;

/** What Bno_Init saw (printed by Stage 2 on failure). */
typedef struct {
    uint8_t  step;          /* last step reached: 1 bus, 2 wait INT, 3 address, 4 reset msg, 5 enable, 6 first report, 7 ok */
    uint8_t  sda_idle, scl_idle;   /* 1 = line high when released (pull-up ok) */
    uint8_t  int_in_reset;  /* 1 = INT high while RST held low (pull-up / wiring ok) */
    uint8_t  int_seen;      /* 1 = INT went low after reset (hub booted, INT wired) */
    uint16_t int_ms;        /* time from reset release to INT low */
    uint8_t  ack_4a, ack_4b;
    uint16_t pkts, read_err;
    uint8_t  reset_seen;    /* 'reset complete' (channel 1, 0x01) recognised */
    uint8_t  hdr_n;         /* first packets seen during init: channel, continuation, length, first byte */
    uint8_t  hdr_ch[8], hdr_cont[8], hdr_b0[8];
    uint16_t hdr_len[8];
} BnoDiag_t;

/** Blocking init (thread mode); may be called again to retry. Returns 0 ok, <0 error:
 *  -1 I2C peripheral, -2 no ACK at 0x4A/0x4B, -3 no "reset complete", -4 command write, -5 no Game RV report. */
int Bno_Init(void);
const BnoDiag_t *Bno_Diag(void);

/** I2C clock for the next Bno_Init: 100000 (long / noisy wiring) or 400000 (default). */
void     Bno_SetI2cSpeed(uint32_t hz);
uint32_t Bno_I2cSpeed(void);

/** Latest published sample (ISR-safe, copy). Returns 0 until the first Game RV. */
uint8_t Bno_Latest(BnoSample_t *out);

/**
 * Thread-mode watchdog: restarts a read whose INT edge was missed or whose transfer hung, and
 * re-initialises the sensor (bus recovery + reset + reports) when it goes silent: >= 20 I2C errors in
 * a row, no Game RV for 100 ms, or the hub reset itself (brown-out). At most one attempt per second.
 * The last sample stays published meanwhile (the caller holds its command on the sample age).
 */
void Bno_Poll(void);

/** TIM2 hook: cuts off an interrupt storm on the IMU lines (thread starvation guard). */
void Bno_StormCheck(void);

/** Called from the blocking waits inside Bno_Init (weak no-op): keep other thread work alive. */
void Bno_IdleHook(void);

const BnoStats_t *Bno_Stats(void);
uint8_t Bno_Address(void);
#endif

#ifdef __cplusplus
}
#endif

#endif /* BNO085_H */
