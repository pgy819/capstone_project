/**
 * stage2.h — Stage 2 levelling platform on the STM32 (build env "los5", -DLOS_STAGE2).
 *
 * Runs beside Stage 1 on the same 500 Hz TIM2 tick and the same servo bus (servo_bus.h):
 *   IMU (bno085.h, INT/DMA) -> platform tilt via the calibrated mount (stage2_kin.h)
 *   -> incremental PI + gyro D -> IK -> goal positions of ID 3, 4, 5.
 * Stage 2 does not depend on the Pi link: it keeps levelling when Stage 1 holds or goes limp.
 * ESTOP (B1 or software) makes all five servos limp.
 *
 * States (Stage2 owns its own, independent of the Stage 1 guard):
 *   OFF       legs limp (fault, "s2 stop", or legs missing/out of range at boot)
 *   RECOVER   write goal = present, then torque on (no jump)          -> RAMP_IN
 *   RAMP_IN   goals ramp to neutral at 30 deg/s (crank)               -> NEUTRAL / RUN
 *   NEUTRAL   hold neutral (not calibrated, levelling off, calibration, direction test)
 *   RUN       levelling; IMU silent > 25 ms -> hold the command; > 500 ms -> fault
 *   RAMP_OUT  fault / stop: ramp to neutral, then torque off           -> OFF
 *   ESTOP     torque off; on a software-ESTOP release -> RECOVER
 *
 * Console on the ST-LINK VCP (USART2, 115200): "help", "s2 stat", "s2 cal level", "s2 cal tilt",
 * "s2 dirtest 3", "s2 dir 1 1 1", "s2 save", ... (see stage2.c). Calibration (IMU mount, servo
 * directions, gains) is stored in flash sector 7 (0x08060000).
 */
#ifndef STAGE2_H
#define STAGE2_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    S2S_OFF = 0,
    S2S_RECOVER,
    S2S_RAMP_IN,
    S2S_NEUTRAL,
    S2S_RUN,
    S2S_RAMP_OUT,
    S2S_ESTOP
} S2State_t;

/** Thread mode, before TIM2 starts: flash record, leg check, torque on at the present position, IMU init. */
void Stage2_Init(void);

/** TIM2 (500 Hz), after the Stage 1 step and before Bus_Flush(). estop = B1 or software ESTOP latched. */
void Stage2_Tick(uint8_t estop);

/** Thread loop: IMU watchdog, console, calibration capture, telemetry, flash save. */
void Stage2_Poll(void);

/** HardFault entry (frame = stacked registers): records PC/LR/CFSR in SRAM, blinks LD2, resets. */
void Stage2_HardFault(const uint32_t *frame);

/** Duration of the whole TIM2 handler in CPU cycles (for "s2 stat"). */
void Stage2_IsrCycles(uint32_t cycles);

S2State_t Stage2_State(void);

#include "link_proto.h"
/** Thread context. cmd = LINK_S2CMD_LEVEL_ON / _OFF / _RESTART (web page via the Pi link). */
void Stage2_Command(uint8_t cmd);
void Stage2_ConsoleRxError(void);   /* USART2 overrun/framing error (ISR): restart console receive */
/** Thread context. Snapshot for the uplink S2 / S2LEGS frames. */
void Stage2_Telemetry(LinkS2_t *s, LinkS2Legs_t *l);

#ifdef __cplusplus
}
#endif

#endif /* STAGE2_H */
