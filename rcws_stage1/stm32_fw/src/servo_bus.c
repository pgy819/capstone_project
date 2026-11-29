/**
 * servo_bus.c — see servo_bus.h. Stage 2 build only.
 */
#if defined(RCWS_STAGE2) && !defined(RCWS_HOST_TEST) && !defined(RCWS_SYSID)
#include "servo_bus.h"

#include "feetech_sts.h"

static uint8_t  s_pos_n, s_tq_n;
static uint8_t  s_pos_id[STS_MAX_SERVOS], s_tq_id[STS_MAX_SERVOS], s_tq_en[STS_MAX_SERVOS];
static uint16_t s_pos[STS_MAX_SERVOS], s_spd[STS_MAX_SERVOS];
static uint8_t  s_rd_want, s_rd_id, s_rd_addr, s_rd_count;

/* receive of the previous tick */
static uint8_t  s_rx[80];
static uint8_t  s_rx_pending, s_rx_id, s_rx_addr, s_rx_count;
static BusStats_t s_stats;

void Bus_Begin(void)
{
    s_pos_n = 0u;
    s_tq_n = 0u;
    s_rd_want = 0u;
}

void Bus_Pos(uint8_t id, uint16_t pos, uint16_t speed)
{
    for (uint8_t i = 0u; i < s_pos_n; i++) {
        if (s_pos_id[i] == id) {
            s_pos[i] = pos;
            s_spd[i] = speed;
            return;
        }
    }
    if (s_pos_n < STS_MAX_SERVOS) {
        s_pos_id[s_pos_n] = id;
        s_pos[s_pos_n] = pos;
        s_spd[s_pos_n] = speed;
        s_pos_n++;
    }
}

void Bus_Torque(uint8_t id, uint8_t enable)
{
    for (uint8_t i = 0u; i < s_tq_n; i++) {
        if (s_tq_id[i] == id) {
            s_tq_en[i] = enable ? 1u : 0u;
            return;
        }
    }
    if (s_tq_n < STS_MAX_SERVOS) {
        s_tq_id[s_tq_n] = id;
        s_tq_en[s_tq_n] = enable ? 1u : 0u;
        s_tq_n++;
    }
}

void Bus_Read(uint8_t id, uint8_t addr, uint8_t count)
{
    s_rd_want = 1u;
    s_rd_id = id;
    s_rd_addr = addr;
    s_rd_count = count;
}

int Bus_TakeRead(uint8_t *id, uint8_t *data, uint8_t *err)
{
    if (!s_rx_pending) {
        return 0;
    }
    s_rx_pending = 0u;
    const uint32_t n = (uint32_t)sizeof(s_rx) - (uint32_t)STS_HUART.RxXferCount;
    (void)HAL_UART_AbortReceive(&STS_HUART);
    *id = s_rx_id;
    if (STS_ParseReadReply(s_rx, n, s_rx_id, s_rx_addr, s_rx_count, data, err)) {
        s_stats.read_ok++;
        return 1;
    }
    s_stats.read_fail++;
    return -1;
}

void Bus_Flush(void)
{
    static uint8_t frame[STS_TX_BUF_LEN];
    uint8_t len = 0u;

    if (s_rx_pending) {                  /* the caller did not collect last tick's reply */
        s_rx_pending = 0u;
        (void)HAL_UART_AbortReceive(&STS_HUART);
    }
    if (s_tq_n == 0u && s_pos_n == 0u && !s_rd_want) {
        return;
    }
    if (STS_HUART.gState != HAL_UART_STATE_READY) {
        s_stats.skipped_busy++;
        return;
    }
    if (s_tq_n) {
        len = STS_BuildSyncByteN(frame, STS_ADDR_TORQUE_ENABLE, s_tq_id, s_tq_en, s_tq_n);
        s_stats.torque_frames++;
    } else if (s_pos_n) {
        len = STS_BuildSyncPosSpeedN(frame, s_pos_id, s_pos, s_spd, s_pos_n);
    }
    if (s_rd_want && (uint8_t)(len + STS_READ_LEN) <= STS_TX_BUF_LEN) {
        len = (uint8_t)(len + STS_BuildRead(&frame[len], s_rd_id, s_rd_addr, s_rd_count));
        /* clear the echo/ORE left by earlier frames (F4: SR then DR), then arm before sending */
        (void)STS_USART->SR;
        (void)STS_USART->DR;
        for (uint32_t i = 0u; i < sizeof(s_rx); i++) {
            s_rx[i] = 0u;                /* an aborted receive must not expose an older reply */
        }
        if (STS_HUART.RxState == HAL_UART_STATE_READY &&
            HAL_UART_Receive_IT(&STS_HUART, s_rx, (uint16_t)sizeof(s_rx)) == HAL_OK) {
            s_rx_pending = 1u;
            s_rx_id = s_rd_id;
            s_rx_addr = s_rd_addr;
            s_rx_count = s_rd_count;
            s_stats.reads++;
        }
    }
    if (STS_SendDMA(frame, len)) {
        s_stats.frames++;
    } else {
        s_stats.skipped_busy++;
        if (s_rx_pending) {
            s_rx_pending = 0u;
            (void)HAL_UART_AbortReceive(&STS_HUART);
        }
    }
}

const BusStats_t *Bus_Stats(void)
{
    return &s_stats;
}
#endif
