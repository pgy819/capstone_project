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
} BnoStats_t;

/** Blocking init (thread mode). Returns 0 ok, <0 error (-1 no device, -2 no reset answer, -3 no reports). */
int Bno_Init(void);

/** Latest published sample (ISR-safe, copy). Returns 0 until the first Game RV. */
uint8_t Bno_Latest(BnoSample_t *out);

/** Thread-mode watchdog: restarts a read whose INT edge was missed or whose transfer hung. */
void Bno_Poll(void);

const BnoStats_t *Bno_Stats(void);
uint8_t Bno_Address(void);
#endif

#ifdef __cplusplus
}
#endif

#endif /* BNO085_H */
