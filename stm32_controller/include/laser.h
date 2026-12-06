/**
 * laser.h — HW-493 laser module (Stage 1 feature; Stage 2 code is not touched)
 *
 * Pin: set LASER_PORT_BASE / LASER_PIN_NUM below. Everything else follows from them.
 *
 *  D7 = PA8 (our wiring v1, 2026-12-03, docs/PINMAP.md §0): the laser works in every build and the
 *    servo bus keeps its RX on D2. This is the default.
 *
 *  D2 = PA10 (team wiring, kept for reference): PA10 is USART1_RX of the servo bus. The team firmware
 *    only writes to the bus, so the laser took D2. With the laser there:
 *      - env nucleo_f401re (Stage 1): laser ON, bus TX-only, no servo reads (boot self-check skipped,
 *        first 5 s slow move to home).
 *      - env rcws5 (Stage 1 + Stage 2): NO laser. Stage 2 needs bus reads every tick (status block
 *        round-robin, present positions at start), so D2 stays USART1_RX exactly as Stage 2 was
 *        verified. Wire the adapter RX to D2 for rcws5.
 *      - env sysid: no laser (reads needed).
 *  D7 = PA8 (or D6 = PB10): free pin. The laser works in every build including rcws5, and the bus
 *    keeps its RX: one wiring for Stage 1 and Stage 2 together (recommended for the 5-axis demo).
 *
 * HW-493 "S" -> pin, "-" -> GND (middle pin N/C). Its own 91 ohm resistor limits the diode
 * current: ~10 mA at 3.3 V (F401: 25 mA per pin max).
 *
 * Control: web ON/OFF only (downlink flag LINK_F_LASER_ON). Interlocks (500 Hz loop): off on any
 * ESTOP (B1 / software), off when the link is stale (> 0.5 s), off in Error_Handler / HardFault,
 * off at reset. The real pin state goes back in STATUS guard bit 7 (LINK_G_LASER).
 */
#ifndef LASER_H
#define LASER_H

#include "stm32f4xx_hal.h"

/* ---- the only two lines to edit when the laser wire moves ---- */
#define LASER_PORT_BASE   GPIOA_BASE
#define LASER_PIN_NUM     8                  /* D7 = PA8 (our wiring v1, docs/PINMAP.md §0). Team wiring: D2 = 10 */

#define LASER_PORT        ((GPIO_TypeDef *)LASER_PORT_BASE)
#define LASER_PIN         ((uint16_t)(1u << LASER_PIN_NUM))
#define LASER_ON_BUS_RX   ((LASER_PORT_BASE == GPIOA_BASE) && (LASER_PIN_NUM == 10))

/* Pins owned by Stage 1 / Stage 2 (docs/PINMAP.md) — the laser must not land on one of them. */
#if (LASER_PORT_BASE == GPIOA_BASE) && (LASER_PIN_NUM == 2 || LASER_PIN_NUM == 3 || LASER_PIN_NUM == 4 || \
                                        LASER_PIN_NUM == 5 || LASER_PIN_NUM == 9 || LASER_PIN_NUM == 13 || \
                                        LASER_PIN_NUM == 14)
#error "laser.h: pin taken (PA2/PA3 VCP, PA4 bus DIR, PA5 LD2, PA9 bus TX, PA13/PA14 SWD)"
#endif
#if (LASER_PORT_BASE == GPIOB_BASE) && (LASER_PIN_NUM == 4 || LASER_PIN_NUM == 5 || LASER_PIN_NUM == 8 || \
                                        LASER_PIN_NUM == 9)
#error "laser.h: pin taken by Stage 2 (PB4 IMU INT, PB5 IMU RST, PB8/PB9 I2C1)"
#endif
#if (LASER_PORT_BASE == GPIOC_BASE) && (LASER_PIN_NUM == 6 || LASER_PIN_NUM == 7 || LASER_PIN_NUM == 13)
#error "laser.h: pin taken (PC6/PC7 Pi link, PC13 B1)"
#endif

/* Which builds drive the laser. A build that needs bus reads never gives PA10 to the laser. */
#if !defined(RCWS_SYSID) && !defined(RCWS_NO_LASER)
#if !(defined(RCWS_STAGE2) && LASER_ON_BUS_RX)
#define RCWS_LASER 1
#endif
#endif

#if defined(RCWS_LASER) && LASER_ON_BUS_RX
#define RCWS_BUS_HAS_RX   0
#define STS_BUS_PINS      (GPIO_PIN_9)                  /* PA9 TX only, PA10 = laser */
#else
#define RCWS_BUS_HAS_RX   1
#define STS_BUS_PINS      (GPIO_PIN_9 | GPIO_PIN_10)    /* PA9 TX / PA10 RX */
#endif

/** One store to BSRR: atomic, ISR-safe, no read-modify-write. No-op in builds without the laser. */
static inline void Laser_Write(uint8_t on)
{
#ifdef RCWS_LASER
    LASER_PORT->BSRR = on ? (uint32_t)LASER_PIN : ((uint32_t)LASER_PIN << 16);
#else
    (void)on;
#endif
}

#endif /* LASER_H */
