/**
 * laser.h — HW-493 laser module (Stage 1 tracking build only)
 *
 * Wiring (as built, team pin map): HW-493 "S" -> D2 = PA10, "-" -> GND (middle pin N/C).
 * The module carries its own 91 ohm series resistor, so the GPIO powers the diode directly:
 * about (3.3 - Vf 2.1 - Vdrop 0.2) / 91 = ~10 mA at 3.3 V (F401: 25 mA per pin max).
 *
 * D2 = PA10 is USART1_RX of the servo bus in the team pin map (ball5_2_best.ino: Uart(PA10, PA9),
 * "D8: TX, D2: RX"). The team firmware only writes to the bus, the adapter RX line is not wired,
 * and the laser took D2. Here, with the laser on PA10 (LASER_ON_BUS_RX = 1):
 *   - USART1 runs TX only, PA10 is a push-pull GPIO (never AF7);
 *   - no servo reads: the boot self-check is skipped (web shows Pan/Tilt "unknown") and the first
 *     5 s after boot move slowly to home (BOOT_SLOW_TICKS), as when the read failed before.
 *   - env sysid and env rcws5 need bus reads: they do not drive the laser and need the adapter RX
 *     wire on D2 (laser unplugged from D2 for those runs).
 * To get reads back in tracking: move the laser to a free pin (D7 = PA8 or D6 = PB10), change
 * LASER_PORT / LASER_PIN, set LASER_ON_BUS_RX to 0 and wire the adapter RX to D2.
 *
 * Control: web ON/OFF only (downlink flag LINK_F_LASER_ON, sent in every AIM frame).
 * Interlocks (500 Hz loop): off on any ESTOP (B1 / software), off when the link is stale
 * (> 0.5 s without a valid AIM frame), off in Error_Handler / HardFault. Off at reset (GPIO low).
 * The actual pin state is reported back in STATUS guard bit 7 (LINK_G_LASER).
 */
#ifndef LASER_H
#define LASER_H

#include "stm32f4xx_hal.h"

#if !defined(RCWS_SYSID) && !defined(RCWS_STAGE2) && !defined(RCWS_NO_LASER)
#define RCWS_LASER 1
#endif

#define LASER_PORT        GPIOA
#define LASER_PIN         GPIO_PIN_10      /* D2 */
#define LASER_ON_BUS_RX   1                /* 1: LASER_PIN is PA10 = USART1_RX (bus TX-only) */

#if defined(RCWS_LASER) && LASER_ON_BUS_RX
#define RCWS_BUS_HAS_RX   0
#define STS_BUS_PINS      (GPIO_PIN_9)                  /* PA9 TX only */
#else
#define RCWS_BUS_HAS_RX   1
#define STS_BUS_PINS      (GPIO_PIN_9 | GPIO_PIN_10)    /* PA9 TX / PA10 RX */
#endif

/** One store to BSRR: atomic, ISR-safe, no read-modify-write. */
static inline void Laser_Write(uint8_t on)
{
#ifdef RCWS_LASER
    LASER_PORT->BSRR = on ? (uint32_t)LASER_PIN : ((uint32_t)LASER_PIN << 16);
#else
    (void)on;
#endif
}

#endif /* LASER_H */
