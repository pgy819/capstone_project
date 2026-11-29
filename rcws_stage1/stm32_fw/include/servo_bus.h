/**
 * servo_bus.h — one servo-bus frame per 2 ms tick shared by Stage 1 (ID 1, 2) and Stage 2 (ID 3, 4, 5).
 * Stage 2 build only (RCWS_STAGE2). Called only from TIM2_IRQHandler.
 *
 *   Bus_Begin()                         start of the tick
 *   Bus_Pos(id, pos, speed)             goal position (SYNC WRITE entry)
 *   Bus_Torque(id, en)                  torque enable; any torque request makes this tick's frame a
 *                                       torque SYNC WRITE (positions skipped for one tick)
 *   Bus_Read(id, addr, count)           at most one READ per tick, appended after the write
 *   Bus_Flush()                         build and send by DMA; skipped (counted) if the bus is busy
 *
 * Budget at 1 Mbps: SYNC WRITE 5 servos 43 B + READ 8 B = 0.51 ms, reply 16 B = 0.16 ms (of 2 ms).
 * The receive is armed BEFORE the frame is sent (the reply follows the last byte with no guaranteed
 * gap); the FE-URT-1 echo lands in the same buffer and STS_ParseReadReply skips it. The reply is
 * parsed on the next tick (Bus_TakeRead).
 */
#ifndef SERVO_BUS_H
#define SERVO_BUS_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint32_t frames, skipped_busy, torque_frames, reads, read_ok, read_fail;
} BusStats_t;

void    Bus_Begin(void);
void    Bus_Pos(uint8_t id, uint16_t pos, uint16_t speed);
void    Bus_Torque(uint8_t id, uint8_t enable);
void    Bus_Read(uint8_t id, uint8_t addr, uint8_t count);
void    Bus_Flush(void);

/** Result of the READ sent on the previous tick: 1 = ok (data, err filled), 0 = none pending, -1 = failed. */
int     Bus_TakeRead(uint8_t *id, uint8_t *data, uint8_t *err);

const BusStats_t *Bus_Stats(void);

#ifdef __cplusplus
}
#endif

#endif /* SERVO_BUS_H */
