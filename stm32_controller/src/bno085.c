/**
 * bno085.c — see bno085.h. SHTP over I2C1: every read starts with the 4-byte header; reading the
 * header alone turns the rest of the packet into a continuation, so the second read of `len` bytes
 * returns a fresh header + the whole payload (same scheme as the Adafruit/SparkFun drivers).
 */
#include "bno085.h"

static int16_t s16(const uint8_t *p)
{
    return (int16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

uint8_t Bno_ParsePacket(const uint8_t *pkt, uint16_t n, BnoParse_t *p)
{
    uint8_t got = 0u;
    /* The continuation bit is NOT a reason to drop: reading the 4-byte header first turns the rest of
       every packet into a "continuation", so the second (full) read always carries bit 15. Oversized
       packets (start-up advertisement) only use channel 0, which is not parsed. */
    if (n < 5u || pkt[2] != BNO_CH_REPORTS) {
        return 0u;                       /* too short or not an input-report channel */
    }
    uint16_t len = (uint16_t)(((uint16_t)pkt[0] | ((uint16_t)pkt[1] << 8)) & 0x7FFFu);
    if (len < n) {
        n = len;
    }
    uint16_t i = 4u;
    while (i < n) {
        const uint8_t id = pkt[i];
        uint16_t rl;
        switch (id) {
        case 0xFBu: case 0xFAu: rl = 5u;  break;  /* base timestamp / timestamp rebase */
        case BNO_ID_GAME_RV:    rl = 12u; break;
        case BNO_ID_GYRO_CAL:   rl = 10u; break;
        case 0x01u: case 0x03u: case 0x04u: case 0x06u: rl = 10u; break;
        case 0x05u: case 0x09u: rl = 14u; break;
        case 0x07u:             rl = 16u; break;
        default:                return got;       /* unknown report: stop, keep what we have */
        }
        if ((uint16_t)(i + rl) > n) {
            break;
        }
        if (id == BNO_ID_GAME_RV) {
            const float k = 1.0f / 16384.0f;             /* Q14 */
            p->q[1] = (float)s16(&pkt[i + 4u]) * k;
            p->q[2] = (float)s16(&pkt[i + 6u]) * k;
            p->q[3] = (float)s16(&pkt[i + 8u]) * k;
            p->q[0] = (float)s16(&pkt[i + 10u]) * k;
            got |= 1u;
        } else if (id == BNO_ID_GYRO_CAL) {
            const float k = 1.0f / 512.0f;               /* Q9 rad/s */
            p->gyro[0] = (float)s16(&pkt[i + 4u]) * k;
            p->gyro[1] = (float)s16(&pkt[i + 6u]) * k;
            p->gyro[2] = (float)s16(&pkt[i + 8u]) * k;
            got |= 2u;
        }
        i = (uint16_t)(i + rl);
    }
    p->got |= got;
    return got;
}

uint8_t Bno_BuildSetFeature(uint8_t *buf, uint8_t seq, uint8_t report_id, uint32_t interval_us)
{
    for (int i = 0; i < 21; i++) {
        buf[i] = 0u;
    }
    buf[0] = 21u;                        /* length incl. header */
    buf[1] = 0u;
    buf[2] = BNO_CH_CONTROL;
    buf[3] = seq;
    buf[4] = 0xFDu;                      /* Set Feature command */
    buf[5] = report_id;
    /* 6 flags, 7-8 change sensitivity = 0 */
    buf[9]  = (uint8_t)(interval_us & 0xFFu);
    buf[10] = (uint8_t)((interval_us >> 8) & 0xFFu);
    buf[11] = (uint8_t)((interval_us >> 16) & 0xFFu);
    buf[12] = (uint8_t)((interval_us >> 24) & 0xFFu);
    /* 13-16 batch interval = 0, 17-20 sensor-specific = 0 */
    return 21u;
}

#if defined(LOS_STAGE2) && !defined(LOS_HOST_TEST)   /* target driver: Stage 2 build only */
#include <string.h>

#include "stm32f4xx_hal.h"
#include "stage2_pins.h"

I2C_HandleTypeDef hi2c1;
static DMA_HandleTypeDef hdma_i2c1_rx;

static uint8_t     s_addr = 0u;               /* 7-bit */
static uint8_t     s_seq_ctrl = 0u;
static volatile uint8_t s_state = 0u;         /* 0 idle, 1 header, 2 body */
static volatile uint32_t s_t_start = 0u;
static uint8_t     s_hdr[4];
static uint8_t     s_buf[BNO_RX_BUF];
static uint16_t    s_len = 0u;
static BnoParse_t  s_parse;
static BnoSample_t s_pub[2];
static volatile uint8_t s_pub_idx = 0u;
static volatile uint8_t s_have = 0u;
static uint32_t    s_seq = 0u;
static BnoStats_t  s_stats;
static BnoDiag_t   s_diag;
static uint8_t     s_init_ok = 0u;           /* Bno_Init succeeded once: automatic recovery armed */
static volatile uint16_t s_err_run = 0u;     /* consecutive I2C errors */
static volatile uint8_t  s_hub_reset = 0u;   /* 'reset complete' seen at run time */
static uint32_t    s_last_recover_ms = 0u;
static uint32_t    s_i2c_hz = 400000u;       /* Bno_SetI2cSpeed: 100 kHz for long / noisy wiring */
static volatile uint32_t s_irq_count = 0u;   /* EXTI4 + I2C1 EV/ER + DMA1_S0 entries (storm detector) */
static volatile uint8_t  s_storm = 0u;       /* storm cut off by Bno_StormCheck -> Bno_Poll re-inits */

__attribute__((weak)) void Bno_IdleHook(void)
{
}

static void wait_ms(uint32_t ms)
{
    const uint32_t t0 = HAL_GetTick();
    while ((HAL_GetTick() - t0) < ms) {
        Bno_IdleHook();
    }
}

#define CYC_PER_MS  (SystemCoreClock / 1000u)

static inline uint8_t int_low(void)
{
    return (HAL_GPIO_ReadPin(S2_IMU_INT_PORT, S2_IMU_INT_PIN) == GPIO_PIN_RESET) ? 1u : 0u;
}

static void dwt_enable(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

static void delay_us(uint32_t us)
{
    const uint32_t t0 = DWT->CYCCNT, n = us * (SystemCoreClock / 1000000u);
    while ((DWT->CYCCNT - t0) < n) {
    }
}

static void publish(void)
{
    const uint8_t w = (uint8_t)(s_pub_idx ^ 1u);
    for (int i = 0; i < 4; i++) { s_pub[w].q[i] = s_parse.q[i]; }
    for (int i = 0; i < 3; i++) { s_pub[w].gyro[i] = s_parse.gyro[i]; }
    s_pub[w].t_cyc = DWT->CYCCNT;
    s_pub[w].seq = ++s_seq;
    s_pub_idx = w;                               /* single store: the reader always sees a complete slot */
    s_have = 1u;
}

static void handle_packet(const uint8_t *pkt, uint16_t n)
{
    s_stats.packets++;
    s_err_run = 0u;
    if (n > 4u && pkt[2] == 1u && pkt[4] == 0x01u) {
        s_hub_reset = 1u;                /* 'reset complete' at run time: counted only. The hub may repeat it
                                            after boot; a real brown-out stops the reports -> age trigger */
    }
    if (pkt[1] & 0x80u) {
        s_stats.cont_skipped++;          /* counted only (expected after a header-only read) */
    }
    const uint8_t got = Bno_ParsePacket(pkt, n, &s_parse);
    if (got & 2u) { s_stats.gyro++; }
    if (got & 1u) {
        s_stats.grv++;
        publish();
    }
}

/* ---- GPIO / I2C / DMA bring-up --------------------------------------------------------------- */
void HAL_I2C_MspInit(I2C_HandleTypeDef *h)
{
    if (h->Instance != S2_IMU_I2C) {
        return;
    }
    GPIO_InitTypeDef g = {0};
    __HAL_RCC_GPIOB_CLK_ENABLE();
    g.Pin = S2_IMU_SCL_PIN | S2_IMU_SDA_PIN;
    g.Mode = GPIO_MODE_AF_OD;
    g.Pull = GPIO_PULLUP;                         /* weak backup; the board pull-ups do the work */
    g.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    g.Alternate = S2_IMU_I2C_AF;
    HAL_GPIO_Init(GPIOB, &g);
    __HAL_RCC_I2C1_CLK_ENABLE();
    __HAL_RCC_DMA1_CLK_ENABLE();

    hdma_i2c1_rx.Instance = S2_IMU_DMA_RX_STREAM;
    hdma_i2c1_rx.Init.Channel = S2_IMU_DMA_RX_CHANNEL;
    hdma_i2c1_rx.Init.Direction = DMA_PERIPH_TO_MEMORY;
    hdma_i2c1_rx.Init.PeriphInc = DMA_PINC_DISABLE;
    hdma_i2c1_rx.Init.MemInc = DMA_MINC_ENABLE;
    hdma_i2c1_rx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
    hdma_i2c1_rx.Init.MemDataAlignment = DMA_MDATAALIGN_BYTE;
    hdma_i2c1_rx.Init.Mode = DMA_NORMAL;
    hdma_i2c1_rx.Init.Priority = DMA_PRIORITY_LOW;
    hdma_i2c1_rx.Init.FIFOMode = DMA_FIFOMODE_DISABLE;
    (void)HAL_DMA_Init(&hdma_i2c1_rx);
    __HAL_LINKDMA(h, hdmarx, hdma_i2c1_rx);
    /* 12-16 field hang ("thread loop stuck", active IRQ 32 = I2C1_ER, imu_step 7, base shaken): an I2C
       error during the RX DMA read makes HAL I2C_ITError test hdmatx->State FIRST. With no TX DMA linked,
       hdmatx is NULL, so it reads garbage from address 0, takes the TX branch and calls
       hdmatx->XferAbortCallback, a word from the vector table, inside the ER interrupt -> never returns.
       A never-used TX handle in state READY sends it down the RX branch (abort RX DMA -> ErrorCallback). */
    static DMA_HandleTypeDef s_dma_tx_unused;
    s_dma_tx_unused.State = HAL_DMA_STATE_READY;
    h->hdmatx = &s_dma_tx_unused;

    HAL_NVIC_SetPriority(I2C1_EV_IRQn, S2_IRQ_PRIO_IMU, 0);
    HAL_NVIC_EnableIRQ(I2C1_EV_IRQn);
    HAL_NVIC_SetPriority(I2C1_ER_IRQn, S2_IRQ_PRIO_IMU, 0);
    HAL_NVIC_EnableIRQ(I2C1_ER_IRQn);
    HAL_NVIC_SetPriority(DMA1_Stream0_IRQn, S2_IRQ_PRIO_IMU, 0);
    HAL_NVIC_EnableIRQ(DMA1_Stream0_IRQn);
}

/* A slave stuck mid-byte (MCU reset during a read) holds SDA low: clock it out, then STOP. */
static void bus_recover(void)
{
    GPIO_InitTypeDef g = {0};
    __HAL_RCC_GPIOB_CLK_ENABLE();
    HAL_GPIO_WritePin(GPIOB, S2_IMU_SCL_PIN | S2_IMU_SDA_PIN, GPIO_PIN_SET);
    g.Pin = S2_IMU_SCL_PIN | S2_IMU_SDA_PIN;
    g.Mode = GPIO_MODE_OUTPUT_OD;
    g.Pull = GPIO_PULLUP;
    g.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOB, &g);
    delay_us(10);
    for (int i = 0; i < 9 && HAL_GPIO_ReadPin(GPIOB, S2_IMU_SDA_PIN) == GPIO_PIN_RESET; i++) {
        HAL_GPIO_WritePin(GPIOB, S2_IMU_SCL_PIN, GPIO_PIN_RESET);
        delay_us(5);
        HAL_GPIO_WritePin(GPIOB, S2_IMU_SCL_PIN, GPIO_PIN_SET);
        delay_us(5);
    }
    HAL_GPIO_WritePin(GPIOB, S2_IMU_SDA_PIN, GPIO_PIN_RESET);   /* STOP: SDA low -> high with SCL high */
    delay_us(5);
    HAL_GPIO_WritePin(GPIOB, S2_IMU_SDA_PIN, GPIO_PIN_SET);
    delay_us(5);
}

static HAL_StatusTypeDef i2c_init(void)
{
    hi2c1.Instance = S2_IMU_I2C;
    hi2c1.Init.ClockSpeed = s_i2c_hz;
    hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
    hi2c1.Init.OwnAddress1 = 0u;
    hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
    hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
    hi2c1.Init.OwnAddress2 = 0u;
    hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
    hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;     /* the BNO085 stretches the clock */
    return HAL_I2C_Init(&hi2c1);
}

static int read_packet_blocking(uint16_t *n)
{
    uint8_t h[4];
    *n = 0u;
    if (HAL_I2C_Master_Receive(&hi2c1, (uint16_t)(s_addr << 1), h, 4u, 20u) != HAL_OK) {
        return -1;
    }
    const uint16_t len = (uint16_t)(((uint16_t)h[0] | ((uint16_t)h[1] << 8)) & 0x7FFFu);
    if (len <= 4u || len == 0x7FFFu) {
        return 0;
    }
    const uint16_t m = (len > BNO_RX_BUF) ? (uint16_t)BNO_RX_BUF : len;
    if (HAL_I2C_Master_Receive(&hi2c1, (uint16_t)(s_addr << 1), s_buf, m, 50u) != HAL_OK) {
        return -1;
    }
    *n = m;
    return 0;
}

static void imu_irqs_off(void)
{
    HAL_NVIC_DisableIRQ(S2_IMU_INT_IRQn);
    HAL_NVIC_DisableIRQ(I2C1_EV_IRQn);
    HAL_NVIC_DisableIRQ(I2C1_ER_IRQn);
    HAL_NVIC_DisableIRQ(DMA1_Stream0_IRQn);
}

int Bno_Init(void)
{
    GPIO_InitTypeDef g = {0};
    imu_irqs_off();                              /* before touching anything: no callback can start a
                                                    transfer on a peripheral that is being reset */
    s_storm = 0u;
    dwt_enable();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_SYSCFG_CLK_ENABLE();

    /* RST: push-pull, start in reset */
    HAL_GPIO_WritePin(S2_IMU_RST_PORT, S2_IMU_RST_PIN, GPIO_PIN_RESET);
    g.Pin = S2_IMU_RST_PIN;
    g.Mode = GPIO_MODE_OUTPUT_PP;
    g.Pull = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(S2_IMU_RST_PORT, &g);
    /* INT: falling edge, pull-up; NVIC stays off until the driver is ready */
    g.Pin = S2_IMU_INT_PIN;
    g.Mode = GPIO_MODE_IT_FALLING;
    g.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(S2_IMU_INT_PORT, &g);
    HAL_NVIC_DisableIRQ(S2_IMU_INT_IRQn);

    HAL_NVIC_DisableIRQ(I2C1_EV_IRQn);           /* re-init (s2 imu init): no stale callbacks */
    HAL_NVIC_DisableIRQ(I2C1_ER_IRQn);
    if (hi2c1.Instance != NULL) {
        (void)HAL_DMA_Abort(&hdma_i2c1_rx);
        __HAL_RCC_I2C1_FORCE_RESET();            /* clears a stuck BUSY flag (F4 I2C erratum) */
        __HAL_RCC_I2C1_RELEASE_RESET();
        (void)HAL_I2C_DeInit(&hi2c1);
    }
    s_state = 0u;                                /* s_have kept: the last sample stays published */
    memset(&s_diag, 0, sizeof(s_diag));

    bus_recover();
    /* lines released by us: both must read high (pull-ups present, nothing shorted) */
    s_diag.sda_idle = (HAL_GPIO_ReadPin(GPIOB, S2_IMU_SDA_PIN) == GPIO_PIN_SET) ? 1u : 0u;
    s_diag.scl_idle = (HAL_GPIO_ReadPin(GPIOB, S2_IMU_SCL_PIN) == GPIO_PIN_SET) ? 1u : 0u;
    s_diag.int_in_reset = int_low() ? 0u : 1u;   /* INT pulled up while the chip is held in reset */
    s_diag.step = 1u;
    if (i2c_init() != HAL_OK) {
        return -1;
    }

    wait_ms(10);
    HAL_GPIO_WritePin(S2_IMU_RST_PORT, S2_IMU_RST_PIN, GPIO_PIN_SET);   /* out of reset */
    /* boot takes ~100 ms; the hub pulls INT low when its first packet is ready */
    s_diag.step = 2u;
    uint32_t t0 = HAL_GetTick();
    while ((HAL_GetTick() - t0) < 1000u && !int_low()) {
        Bno_IdleHook();
    }
    s_diag.int_ms = (uint16_t)(HAL_GetTick() - t0);
    s_diag.int_seen = int_low();
    if (!s_diag.int_seen) {
        wait_ms(200);                             /* INT not wired? still try the bus */
    }

    s_diag.step = 3u;
    s_addr = 0u;
    s_diag.ack_4a = (HAL_I2C_IsDeviceReady(&hi2c1, (uint16_t)(S2_IMU_I2C_ADDR_7B << 1), 5u, 10u) == HAL_OK) ? 1u : 0u;
    s_diag.ack_4b = (HAL_I2C_IsDeviceReady(&hi2c1, (uint16_t)((S2_IMU_I2C_ADDR_7B + 1u) << 1), 5u, 10u) == HAL_OK) ? 1u : 0u;
    if (s_diag.ack_4a) {
        s_addr = S2_IMU_I2C_ADDR_7B;
    } else if (s_diag.ack_4b) {
        s_addr = S2_IMU_I2C_ADDR_7B + 1u;                                 /* AD0 high: 0x4B */
    } else {
        return -2;
    }

    /* drain the start-up advertisement (channel 0) and wait for "reset complete" (channel 1, 0x01) */
    s_diag.step = 4u;
    uint8_t reset_seen = 0u;
    t0 = HAL_GetTick();
    uint32_t t_last = t0;
    while ((HAL_GetTick() - t0) < 1500u) {
        if (int_low()) {
            uint16_t n;
            const int rr = read_packet_blocking(&n);
            if (rr != 0) {
                s_diag.read_err++;
            } else if (n > 4u) {
                s_diag.pkts++;
                if (s_diag.hdr_n < 8u) {
                    const uint8_t k = s_diag.hdr_n++;
                    s_diag.hdr_ch[k] = s_buf[2];
                    s_diag.hdr_cont[k] = (uint8_t)((s_buf[1] & 0x80u) ? 1u : 0u);
                    s_diag.hdr_len[k] = (uint16_t)(((uint16_t)s_buf[0] | ((uint16_t)s_buf[1] << 8)) & 0x7FFFu);
                    s_diag.hdr_b0[k] = s_buf[4];
                }
                if (s_buf[2] == 1u && s_buf[4] == 0x01u) {
                    reset_seen = 1u;
                }
                t_last = HAL_GetTick();
            }
        } else if (reset_seen && (HAL_GetTick() - t_last) > 100u) {
            break;
        } else {
            Bno_IdleHook();
        }
    }
    s_diag.reset_seen = reset_seen;
    if (!reset_seen && s_diag.pkts == 0u) {
        return -3;                       /* nothing at all came out of the hub */
    }
    /* packets arrived but no recognised 'reset complete': go on, the first Game RV decides */

    s_diag.step = 5u;
    uint8_t cmd[21];
    (void)Bno_BuildSetFeature(cmd, s_seq_ctrl++, BNO_ID_GAME_RV, BNO_REPORT_US);
    if (HAL_I2C_Master_Transmit(&hi2c1, (uint16_t)(s_addr << 1), cmd, 21u, 20u) != HAL_OK) {
        return -4;
    }
    wait_ms(5);
    (void)Bno_BuildSetFeature(cmd, s_seq_ctrl++, BNO_ID_GYRO_CAL, BNO_REPORT_US);
    if (HAL_I2C_Master_Transmit(&hi2c1, (uint16_t)(s_addr << 1), cmd, 21u, 20u) != HAL_OK) {
        return -4;
    }

    s_diag.step = 6u;
    const uint32_t seq0 = s_seq;
    t0 = HAL_GetTick();
    while (s_seq == seq0 && (HAL_GetTick() - t0) < 500u) {
        Bno_IdleHook();
        if (int_low()) {
            uint16_t n;
            if (read_packet_blocking(&n) == 0 && n > 4u) {
                handle_packet(s_buf, n);
            }
        }
    }
    if (s_seq == seq0) {
        return -5;
    }

    s_diag.step = 7u;
    s_state = 0u;
    s_err_run = 0u;
    s_hub_reset = 0u;
    s_init_ok = 1u;
    __HAL_GPIO_EXTI_CLEAR_IT(S2_IMU_INT_PIN);
    HAL_NVIC_SetPriority(S2_IMU_INT_IRQn, S2_IRQ_PRIO_IMU, 0);
    HAL_NVIC_EnableIRQ(S2_IMU_INT_IRQn);
    return 0;
}

/* ---- runtime ---------------------------------------------------------------------------------- */
static void start_header_read(void)
{
    s_t_start = DWT->CYCCNT;
    if (HAL_I2C_Master_Receive_DMA(&hi2c1, (uint16_t)(s_addr << 1), s_hdr, 4u) != HAL_OK) {
        s_stats.i2c_err++;                   /* e.g. BUSY flag stuck after a glitch on the lines */
        if (s_err_run < 0xFFFFu) { s_err_run++; }
        s_state = 0u;
    }
}

static void try_start(void)
{
    const uint32_t pm = __get_PRIMASK();
    __disable_irq();
    const uint8_t go = (s_state == 0u) ? 1u : 0u;
    if (go) {
        s_state = 1u;
    }
    __set_PRIMASK(pm);
    if (go) {
        start_header_read();
    }
}

void HAL_GPIO_EXTI_Callback(uint16_t pin)
{
    if (pin == S2_IMU_INT_PIN) {
        try_start();
    }
}

void HAL_I2C_MasterRxCpltCallback(I2C_HandleTypeDef *h)
{
    if (h->Instance != S2_IMU_I2C) {
        return;
    }
    if (s_state == 1u) {
        const uint16_t len = (uint16_t)(((uint16_t)s_hdr[0] | ((uint16_t)s_hdr[1] << 8)) & 0x7FFFu);
        if (len <= 4u || len == 0x7FFFu) {
            s_state = 0u;
        } else {
            s_len = (len > BNO_RX_BUF) ? (uint16_t)BNO_RX_BUF : len;
            s_state = 2u;
            if (HAL_I2C_Master_Receive_DMA(&hi2c1, (uint16_t)(s_addr << 1), s_buf, s_len) != HAL_OK) {
                s_stats.i2c_err++;
                s_state = 0u;
            }
            return;
        }
    } else if (s_state == 2u) {
        handle_packet(s_buf, s_len);
        s_state = 0u;
    }
    if (int_low()) {                     /* more data waiting: INT stays low, no new edge */
        try_start();
    }
}

void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *h)
{
    if (h->Instance == S2_IMU_I2C) {
        s_stats.i2c_err++;
        if (s_err_run < 0xFFFFu) { s_err_run++; }
        s_state = 0u;
    }
}

void Bno_Poll(void)
{
    /* A failed re-init clears s_addr (address probe). Once the sensor has worked, keep retrying anyway:
       returning on s_addr == 0 here stopped the recovery for good after one failed attempt. */
    if (s_addr == 0u && !s_init_ok) {
        return;
    }
    if (s_hub_reset) {
        s_hub_reset = 0u;
        s_stats.hub_resets++;
    }
    if (s_init_ok) {
        const uint32_t now = HAL_GetTick();
        uint32_t age_ms = 0xFFFFFFFFu;
        if (s_have) {
            /* sample time FIRST, then "now": the INT/DMA callback (priority 4) can publish a newer sample
               between the two reads; read the other way round the difference goes negative (~51 s) */
            const uint32_t t_s = s_pub[s_pub_idx].t_cyc;
            __DMB();
            const int32_t d = (int32_t)(DWT->CYCCNT - t_s);
            age_ms = (d > 0) ? (uint32_t)d / CYC_PER_MS : 0u;
        }
        const uint8_t reason = s_storm ? 3u : ((s_err_run >= 20u) ? 1u : ((age_ms > 100u) ? 2u : 0u));
        if (reason && (now - s_last_recover_ms) >= 1000u) {
            s_last_recover_ms = now;
            s_stats.last_reason = reason;
            s_stats.last_age_ms = age_ms;
            s_stats.last_err_run = s_err_run;
            const int r = Bno_Init();                /* ~0.3 s; Bno_IdleHook keeps the Pi link drained */
            if (r == 0) { s_stats.recoveries++; } else { s_stats.recover_fail++; }
            return;
        }
    }
    if (s_addr == 0u) {
        return;                          /* no working address until the next successful re-init */
    }
    const uint8_t st = s_state;
    if (st != 0u && (DWT->CYCCNT - s_t_start) > 20u * CYC_PER_MS) {
        /* transfer hung (clock stretched forever, lost callback): reset the peripheral */
        HAL_NVIC_DisableIRQ(S2_IMU_INT_IRQn);
        (void)HAL_DMA_Abort(&hdma_i2c1_rx);
        __HAL_RCC_I2C1_FORCE_RESET();
        __HAL_RCC_I2C1_RELEASE_RESET();
        (void)HAL_I2C_DeInit(&hi2c1);
        bus_recover();
        (void)i2c_init();
        s_state = 0u;
        s_stats.restarts++;
        __HAL_GPIO_EXTI_CLEAR_IT(S2_IMU_INT_PIN);
        HAL_NVIC_EnableIRQ(S2_IMU_INT_IRQn);
    } else if (st == 0u && int_low()) {
        try_start();                     /* missed edge */
    }
}

uint8_t Bno_Latest(BnoSample_t *out)
{
    if (!s_have) {
        return 0u;
    }
    *out = s_pub[s_pub_idx];
    return 1u;
}

const BnoStats_t *Bno_Stats(void)
{
    return &s_stats;
}

uint8_t Bno_Address(void)
{
    return s_addr;
}

const BnoDiag_t *Bno_Diag(void)
{
    return &s_diag;
}

void Bno_SetI2cSpeed(uint32_t hz)
{
    s_i2c_hz = (hz <= 100000u) ? 100000u : 400000u;   /* applied by the next Bno_Init */
}

uint32_t Bno_I2cSpeed(void)
{
    return s_i2c_hz;
}

/* ---- vectors (NVIC priority 4: below TIM2 and the Pi link) ------------------------------------ */
void EXTI4_IRQHandler(void)
{
    s_irq_count++;
    HAL_GPIO_EXTI_IRQHandler(S2_IMU_INT_PIN);
}

void I2C1_EV_IRQHandler(void)
{
    s_irq_count++;
    HAL_I2C_EV_IRQHandler(&hi2c1);
}

void I2C1_ER_IRQHandler(void)
{
    s_irq_count++;
    HAL_I2C_ER_IRQHandler(&hi2c1);
}

void DMA1_Stream0_IRQHandler(void)
{
    s_irq_count++;
    HAL_DMA_IRQHandler(&hdma_i2c1_rx);
}

/* TIM2 (priority 2, above the IMU lines): a stuck I2C/EXTI interrupt re-firing endlessly starves the thread
   loop and SysTick (HAL_GetTick stops, every timeout becomes infinite). Normal traffic is ~4 entries per
   2 ms tick (200 Hz x 2 reports); far above that the IMU lines are switched off and Bno_Poll re-inits. */
void Bno_StormCheck(void)
{
    static uint32_t last;
    const uint32_t c = s_irq_count;
    const uint32_t d = c - last;
    last = c;
    if (d > 200u && !s_storm) {
        imu_irqs_off();
        s_storm = 1u;
        s_stats.storms++;
    }
}
#endif /* LOS_STAGE2 && !LOS_HOST_TEST */
