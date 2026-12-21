/*
 * ads1115.c - TI ADS1115 on I2C, one single-shot conversion per timer tick.
 * See ads1115.h.
 *
 * Each tick (interrupt context):
 *     read the conversion started last tick  -> sink(code)   (I2C, ~120 us at 400 kHz)
 *     start this tick's conversion            (I2C, ~100 us)
 * The conversion itself then runs for ~1.2 ms (860 SPS setting) and is read at
 * the next tick, so each sample is timed by the STM32's timer, not the ADC clock.
 */
#include "ads1115.h"

#ifdef HAL_I2C_MODULE_ENABLED
#include <string.h>

#define REG_CONV      0x00u
#define REG_CONFIG    0x01u
#define CFG_OS        0x8000u   /* write 1: start a conversion. Reads 1 when idle */
#define CFG_SINGLE    0x0100u   /* single-shot: power down after each conversion */
#define CFG_COMP_OFF  0x0003u   /* comparator off, ALERT/RDY pin high-impedance */
#define T_MS          10u       /* timeout of the blocking start-up transfers */
#define STUCK_TICKS   50u       /* ticks in a row with the bus busy before a restart */

static I2C_HandleTypeDef *s_i2c;
static uint16_t     s_dev;      /* address as HAL wants it (7-bit << 1) */
static uint8_t      s_go[2];    /* config with OS = 1: writing it starts a conversion */
static uint8_t      s_rx[2];
static ADS1115_Info s_info;
static volatile ADS1115_Sink s_sink;

static volatile uint8_t  s_busy;       /* one of our transfers is running */
static volatile uint8_t  s_pending;    /* a conversion was started and not read yet */
static volatile uint8_t  s_hold;       /* 1 while the main loop restarts the bus */
static volatile uint8_t  s_have_last;
static volatile uint32_t s_tick;       /* timer ticks since ADS1115_Start */
static volatile uint32_t s_now;        /* the tick being served */
static volatile uint32_t s_conv_tick;  /* tick the running conversion belongs to */
static volatile uint32_t s_last_tick;  /* tick of the last sample delivered */
static volatile uint32_t s_stuck;      /* ticks in a row that could not start */
static volatile uint32_t s_errors;
static volatile uint32_t s_samples;
static uint32_t          s_restarts;

/* ---------------- microseconds from the cycle counter ---------------- */

static void dwt_on(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

static uint32_t us_since(uint32_t c0)
{
    return (DWT->CYCCNT - c0) / (SystemCoreClock / 1000000u);
}

static void delay_us(uint32_t us)
{
    uint32_t c0 = DWT->CYCCNT;
    while (us_since(c0) < us) {
    }
}

/* ---------------- start-up ---------------- */

static int pin_is_af(GPIO_TypeDef *port, uint16_t pin)
{
    uint32_t n = 0;
    while (n < 15u && !(pin & (1u << n))) n++;
    return ((port->MODER >> (2u * n)) & 3u) == 2u;    /* 2 = alternate function */
}

/* If the STM32 is reset in the middle of a read, the ADS1115 can be left
 * holding SDA low, and the bus stays blocked until the board loses power.
 * Clock it free (up to 9 pulses on SCL), send a STOP, then start the I2C again. */
static void bus_free(void)
{
    GPIO_InitTypeDef g = {0};

    HAL_I2C_DeInit(s_i2c);                                /* pins become plain inputs */
    s_info.scl = (uint8_t)(HAL_GPIO_ReadPin(ADS1115_SCL_PORT, ADS1115_SCL_PIN) == GPIO_PIN_SET);
    s_info.sda = (uint8_t)(HAL_GPIO_ReadPin(ADS1115_SDA_PORT, ADS1115_SDA_PIN) == GPIO_PIN_SET);

    HAL_GPIO_WritePin(ADS1115_SCL_PORT, ADS1115_SCL_PIN, GPIO_PIN_SET);
    HAL_GPIO_WritePin(ADS1115_SDA_PORT, ADS1115_SDA_PIN, GPIO_PIN_SET);
    g.Mode  = GPIO_MODE_OUTPUT_OD;
    g.Pull  = GPIO_PULLUP;
    g.Speed = GPIO_SPEED_FREQ_LOW;
    g.Pin   = ADS1115_SCL_PIN;
    HAL_GPIO_Init(ADS1115_SCL_PORT, &g);
    g.Pin   = ADS1115_SDA_PIN;
    HAL_GPIO_Init(ADS1115_SDA_PORT, &g);
    delay_us(10);

    for (int i = 0; i < 9 && HAL_GPIO_ReadPin(ADS1115_SDA_PORT, ADS1115_SDA_PIN) == GPIO_PIN_RESET; i++) {
        s_info.freed = 1;
        HAL_GPIO_WritePin(ADS1115_SCL_PORT, ADS1115_SCL_PIN, GPIO_PIN_RESET);
        delay_us(5);
        HAL_GPIO_WritePin(ADS1115_SCL_PORT, ADS1115_SCL_PIN, GPIO_PIN_SET);
        delay_us(5);
    }
    /* STOP = SDA going high while SCL is high */
    HAL_GPIO_WritePin(ADS1115_SCL_PORT, ADS1115_SCL_PIN, GPIO_PIN_RESET);
    delay_us(5);
    HAL_GPIO_WritePin(ADS1115_SDA_PORT, ADS1115_SDA_PIN, GPIO_PIN_RESET);
    delay_us(5);
    HAL_GPIO_WritePin(ADS1115_SCL_PORT, ADS1115_SCL_PIN, GPIO_PIN_SET);
    delay_us(5);
    HAL_GPIO_WritePin(ADS1115_SDA_PORT, ADS1115_SDA_PIN, GPIO_PIN_SET);
    delay_us(5);

    HAL_I2C_Init(s_i2c);                                  /* pins back to I2C */
}

static int reg_read(uint8_t reg, uint16_t *v)
{
    uint8_t b[2];
    if (HAL_I2C_Mem_Read(s_i2c, s_dev, reg, I2C_MEMADD_SIZE_8BIT, b, 2, T_MS) != HAL_OK) return 0;
    *v = (uint16_t)(((uint16_t)b[0] << 8) | b[1]);
    return 1;
}

static int reg_write(uint8_t reg, uint16_t v)
{
    uint8_t b[2] = { (uint8_t)(v >> 8), (uint8_t)v };
    return HAL_I2C_Mem_Write(s_i2c, s_dev, reg, I2C_MEMADD_SIZE_8BIT, b, 2, T_MS) == HAL_OK;
}

int ADS1115_Init(I2C_HandleTypeDef *hi2c, uint16_t mux, uint16_t pga, uint16_t dr)
{
    static const uint8_t addr[4] = { 0x48, 0x49, 0x4A, 0x4B };
    const uint16_t cfg = (uint16_t)(mux | pga | CFG_SINGLE | dr | CFG_COMP_OFF);
    uint16_t v = 0;
    uint32_t c0;

    s_i2c  = hi2c;
    s_sink = 0;
    memset(&s_info, 0, sizeof s_info);
    s_info.expect = (uint16_t)(cfg | CFG_OS);
    dwt_on();

    s_info.pins_ok = (uint8_t)(pin_is_af(ADS1115_SCL_PORT, ADS1115_SCL_PIN) &&
                               pin_is_af(ADS1115_SDA_PORT, ADS1115_SDA_PIN));
    if (s_info.pins_ok) bus_free();

    for (int i = 0; i < 4 && !s_info.addr; i++) {
        if (HAL_I2C_IsDeviceReady(hi2c, (uint16_t)(addr[i] << 1), 2, T_MS) == HAL_OK) {
            s_info.addr = addr[i];
        }
    }
    if (!s_info.addr) return ADS1115_NO_ANSWER;
    s_dev = (uint16_t)(s_info.addr << 1);

    /* config with OS = 0: sets everything, starts nothing. OS reads back as 1 (idle). */
    if (!reg_write(REG_CONFIG, cfg) || !reg_read(REG_CONFIG, &v)) return ADS1115_I2C_ERROR;
    s_info.config = v;
    if ((v & 0x7FFFu) != cfg) return ADS1115_BAD_CONFIG;

    s_go[0] = (uint8_t)((cfg | CFG_OS) >> 8);
    s_go[1] = (uint8_t)cfg;

    /* time one conversion: start it, poll OS until the chip is idle again */
    if (HAL_I2C_Mem_Write(hi2c, s_dev, REG_CONFIG, I2C_MEMADD_SIZE_8BIT, s_go, 2, T_MS) != HAL_OK) {
        return ADS1115_I2C_ERROR;
    }
    c0 = DWT->CYCCNT;
    do {
        if (!reg_read(REG_CONFIG, &v)) return ADS1115_I2C_ERROR;
    } while (!(v & CFG_OS) && us_since(c0) < 20000u);
    s_info.conv_us = us_since(c0);

    /* time what each sample costs on the bus: read the result, start the next */
    c0 = DWT->CYCCNT;
    if (!reg_read(REG_CONV, &v) ||
        HAL_I2C_Mem_Write(hi2c, s_dev, REG_CONFIG, I2C_MEMADD_SIZE_8BIT, s_go, 2, T_MS) != HAL_OK) {
        return ADS1115_I2C_ERROR;
    }
    s_info.xfer_us = us_since(c0);
    HAL_Delay(3);                                         /* let that conversion finish */
    return ADS1115_OK;
}

const ADS1115_Info *ADS1115_GetInfo(void) { return &s_info; }
uint32_t ADS1115_Errors(void)             { return s_errors; }
uint32_t ADS1115_Restarts(void)           { return s_restarts; }
uint32_t ADS1115_Ticks(void)              { return s_tick; }
uint32_t ADS1115_Samples(void)            { return s_samples; }

/* ---------------- sampling (interrupt context) ---------------- */

static void start_conversion(void)
{
    s_conv_tick = s_now;
    if (HAL_I2C_Mem_Write_IT(s_i2c, s_dev, REG_CONFIG, I2C_MEMADD_SIZE_8BIT, s_go, 2) != HAL_OK) {
        s_errors++;
        s_pending = 0;
        s_busy = 0;
    }
}

void ADS1115_Start(ADS1115_Sink sink)
{
    s_sink = 0;
    s_tick = 0;
    s_samples = 0;
    s_errors = 0;
    s_restarts = 0;
    s_stuck = 0;
    s_have_last = 0;
    s_pending = 0;
    s_busy = 0;
    s_sink = sink;
}

void ADS1115_OnTick(void)
{
    uint32_t t;
    if (!s_sink || s_hold) return;
    t = s_tick++;
    if (s_busy || __HAL_I2C_GET_FLAG(s_i2c, I2C_FLAG_BUSY)) {
        s_errors++;                     /* last transfer not done: this sample is lost */
        s_stuck++;
        return;
    }
    s_stuck = 0;
    s_now = t;
    s_busy = 1;
    if (s_pending) {
        if (HAL_I2C_Mem_Read_IT(s_i2c, s_dev, REG_CONV, I2C_MEMADD_SIZE_8BIT, s_rx, 2) != HAL_OK) {
            s_errors++;
            s_pending = 0;
            s_busy = 0;
        }
    } else {
        start_conversion();
    }
}

void HAL_I2C_MemRxCpltCallback(I2C_HandleTypeDef *hi2c)
{
    ADS1115_Sink sink = s_sink;
    uint32_t d;
    if (hi2c != s_i2c || !sink) return;

    d = s_conv_tick - s_last_tick;
    if (!s_have_last || d == 0u) d = 1u;
    s_last_tick = s_conv_tick;
    s_have_last = 1;
    s_pending = 0;
    s_samples++;
    sink((int16_t)(((uint16_t)s_rx[0] << 8) | s_rx[1]), d - 1u);

    if (s_hold) {
        s_busy = 0;
        return;
    }
    start_conversion();                 /* this tick's conversion */
}

void HAL_I2C_MemTxCpltCallback(I2C_HandleTypeDef *hi2c)
{
    if (hi2c != s_i2c) return;
    s_pending = 1;                      /* conversion running, read it next tick */
    s_busy = 0;
}

void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *hi2c)
{
    if (hi2c != s_i2c) return;
    s_errors++;
    s_pending = 0;
    s_busy = 0;
}

/* ---------------- main loop ---------------- */

void ADS1115_Service(void)
{
    if (!s_sink || s_stuck < STUCK_TICKS || !s_info.pins_ok) return;
    s_hold = 1;                         /* ticks do nothing meanwhile */
    bus_free();
    s_pending = 0;
    s_busy = 0;
    s_stuck = 0;
    s_restarts++;
    s_hold = 0;
}

#endif /* HAL_I2C_MODULE_ENABLED */
