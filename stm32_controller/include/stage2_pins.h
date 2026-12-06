/**
 * stage2_pins.h — Stage 2 (BNO085 IMU) pin / DMA / NVIC reservation for NUCLEO-F401RE.
 *
 * Single source of truth: docs/PINMAP.md. Used by the rcws5 build (-DRCWS_STAGE2): bno085.c.
 *
 * Already taken by Stage 1 (do not reuse):
 *   PA9/PA10 USART1 servo bus (DMA2_S7), PC6/PC7 USART6 Pi link (DMA2_S1/S6),
 *   PA2/PA3 USART2 VCP, PA4 bus DIR, PA5 LD2, PC13 B1 (EXTI15_10), TIM2 500 Hz, TIM5 (sysid)
 *   NVIC: bus 1, TIM2 2, Pi link 3, SysTick 15
 */
#ifndef STAGE2_PINS_H
#define STAGE2_PINS_H

#include "stm32f4xx_hal.h"

/* I2C1 on Arduino D15 (SCL) / D14 (SDA), AF4, open-drain, board pull-ups */
#define S2_IMU_I2C              I2C1
#define S2_IMU_SCL_PORT         GPIOB
#define S2_IMU_SCL_PIN          GPIO_PIN_8
#define S2_IMU_SDA_PORT         GPIOB
#define S2_IMU_SDA_PIN          GPIO_PIN_9
#define S2_IMU_I2C_AF           GPIO_AF4_I2C1
#define S2_IMU_I2C_ADDR_7B      0x4Au           /* AD0 = GND; 0x4B if AD0 high [VERIFY] */

/* H_INTN on D5 = PB4 -> EXTI4 (own vector, no sharing with PC13/EXTI15_10), falling edge */
#define S2_IMU_INT_PORT         GPIOB
#define S2_IMU_INT_PIN          GPIO_PIN_4
#define S2_IMU_INT_IRQn         EXTI4_IRQn

/* NRST on D4 = PB5, push-pull output, active low */
#define S2_IMU_RST_PORT         GPIOB
#define S2_IMU_RST_PIN          GPIO_PIN_5

/* DMA1 is unused by Stage 1 (RM0368 Table 28: I2C1_RX S0/C1). I2C TX is only the two Set Feature
   commands at init (blocking), so no TX stream is taken: DMA1_Stream6 stays free (USART2_TX option). */
#define S2_IMU_DMA_RX_STREAM    DMA1_Stream0
#define S2_IMU_DMA_RX_CHANNEL   DMA_CHANNEL_1

/* EXTI4, I2C1_EV/ER, DMA1_S0 below TIM2 (2) and the Pi link (3); USART2 console RX at 5 */
#define S2_IRQ_PRIO_IMU         4u

#define S2_PRIO_TIM2_REF        2u   /* keep in sync with main.c HAL_TIM_Base_MspInit */
#define S2_PRIO_PILINK_REF      3u   /* keep in sync with main.c USART6 / DMA2_S1 / DMA2_S6 */
_Static_assert(S2_IRQ_PRIO_IMU > S2_PRIO_TIM2_REF,   "IMU IRQs must not preempt TIM2");
_Static_assert(S2_IRQ_PRIO_IMU > S2_PRIO_PILINK_REF, "IMU IRQs must not preempt the Pi link");

#endif /* STAGE2_PINS_H */
