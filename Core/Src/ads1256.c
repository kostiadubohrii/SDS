/*
 * ads1256.c - minimal ADS1256 driver for STM32 HAL
 * See ads1256.h for the CubeMX settings it expects.
 *
 * Timing (datasheet, tCLKIN = 1 / 7.68 MHz = 130 ns):
 *   t6  = 50 tCLKIN = 6.5 us  wait between RDATA/RREG and reading data
 *   t11 =  4 tCLKIN = 0.5 us  after WREG/RREG/RDATA, 24 tCLKIN = 3.1 us after SYNC
 * The delays below are rounded up generously; longer is always safe.
 */
#include "ads1256.h"

static SPI_HandleTypeDef *ads_spi;

#define CS_LOW()      HAL_GPIO_WritePin(ADS_CS_GPIO_Port, ADS_CS_Pin, GPIO_PIN_RESET)
#define CS_HIGH()     HAL_GPIO_WritePin(ADS_CS_GPIO_Port, ADS_CS_Pin, GPIO_PIN_SET)
#define DRDY_IS_LOW() (HAL_GPIO_ReadPin(ADS_DRDY_GPIO_Port, ADS_DRDY_Pin) == GPIO_PIN_RESET)

/* Busy-wait of at least `us` microseconds. Each loop pass takes >= 4 CPU
 * cycles, so this never waits too little (it may wait a bit longer). */
static void delay_us(uint32_t us)
{
    volatile uint32_t n = (SystemCoreClock / 4000000U + 1U) * us;
    while (n--) {
        __NOP();
    }
}

static void spi_tx(uint8_t b)
{
    HAL_SPI_Transmit(ads_spi, &b, 1, 10);
}

static uint8_t spi_rx(void)
{
    uint8_t tx = 0x00, rx = 0x00;
    HAL_SPI_TransmitReceive(ads_spi, &tx, &rx, 1, 10);
    return rx;
}

static int wait_drdy(uint32_t timeout_ms)
{
    uint32_t t0 = HAL_GetTick();
    while (!DRDY_IS_LOW()) {
        if (HAL_GetTick() - t0 > timeout_ms) {
            return 0;
        }
    }
    return 1;
}

static void send_cmd(uint8_t cmd)
{
    CS_LOW();
    delay_us(2);
    spi_tx(cmd);
    delay_us(5);
    CS_HIGH();
    delay_us(2);
}

void ADS1256_WriteReg(uint8_t reg, uint8_t value)
{
    CS_LOW();
    delay_us(2);
    spi_tx(ADS_CMD_WREG | (reg & 0x0F));
    spi_tx(0x00);                 /* number of registers - 1 */
    spi_tx(value);
    delay_us(2);
    CS_HIGH();
    delay_us(2);
}

uint8_t ADS1256_ReadReg(uint8_t reg)
{
    uint8_t v;
    CS_LOW();
    delay_us(2);
    spi_tx(ADS_CMD_RREG | (reg & 0x0F));
    spi_tx(0x00);                 /* number of registers - 1 */
    delay_us(8);                  /* t6 */
    v = spi_rx();
    delay_us(2);
    CS_HIGH();
    delay_us(2);
    return v;
}

uint8_t ADS1256_ReadStatus(void)
{
    return ADS1256_ReadReg(ADS_REG_STATUS);
}

int ADS1256_DataReady(void)
{
    return DRDY_IS_LOW();
}

void ADS1256_SetMux(uint8_t mux)
{
    wait_drdy(100);
    ADS1256_WriteReg(ADS_REG_MUX, mux);
    send_cmd(ADS_CMD_SYNC);
    send_cmd(ADS_CMD_WAKEUP);
}

int ADS1256_Init(SPI_HandleTypeDef *hspi, uint8_t mux, ads_pga_t pga,
                 uint8_t drate, int buffer_on)
{
    ads_spi = hspi;
    CS_HIGH();
    HAL_Delay(50);                         /* let the module's supplies settle */

    send_cmd(ADS_CMD_RESET);
    HAL_Delay(5);
    if (!wait_drdy(1000)) {
        return -1;
    }
    send_cmd(ADS_CMD_SDATAC);              /* make sure continuous-read mode is off */

    /* STATUS: MSB first, auto-cal off (we calibrate explicitly below), buffer on/off */
    ADS1256_WriteReg(ADS_REG_STATUS, buffer_on ? 0x02 : 0x00);
    ADS1256_WriteReg(ADS_REG_MUX, mux);
    /* ADCON: clock output off (less noise), sensor-detect off, PGA */
    ADS1256_WriteReg(ADS_REG_ADCON, (uint8_t)(pga & 0x07));
    ADS1256_WriteReg(ADS_REG_DRATE, drate);

    send_cmd(ADS_CMD_SELFCAL);             /* offset + gain self-calibration */
    if (!wait_drdy(2000)) {
        return -2;
    }
    return 0;
}

int32_t ADS1256_ReadSample(void)
{
    uint8_t b2, b1, b0;
    int32_t v;

    while (!DRDY_IS_LOW()) {
        /* wait for the next conversion */
    }
    CS_LOW();
    delay_us(1);
    spi_tx(ADS_CMD_RDATA);
    delay_us(8);                           /* t6 */
    b2 = spi_rx();
    b1 = spi_rx();
    b0 = spi_rx();
    delay_us(1);
    CS_HIGH();

    v = ((int32_t)b2 << 16) | ((int32_t)b1 << 8) | (int32_t)b0;
    if (v & 0x800000) {
        v -= 0x1000000;                    /* sign-extend 24-bit two's complement */
    }
    return v;
}

int32_t ADS1256_SwitchRead(uint8_t next_mux)
{
    uint8_t w[3] = { (uint8_t)(ADS_CMD_WREG | ADS_REG_MUX), 0x00, next_mux };
    uint8_t tx[3] = { 0x00, 0x00, 0x00 };
    uint8_t rx[3] = { 0x00, 0x00, 0x00 };
    int32_t v;

    CS_LOW();
    delay_us(1);
    HAL_SPI_Transmit(ads_spi, w, 3, 10);   /* MUX = the next input pair */
    delay_us(1);                           /* t11 after WREG: 4 tCLKIN */
    spi_tx(ADS_CMD_SYNC);
    delay_us(4);                           /* t11 after SYNC: 24 tCLKIN = 3.1 us */
    spi_tx(ADS_CMD_WAKEUP);                /* the next pair's conversion starts here */
    delay_us(1);
    spi_tx(ADS_CMD_RDATA);                 /* the conversion that just finished */
    delay_us(8);                           /* t6 */
    HAL_SPI_TransmitReceive(ads_spi, tx, rx, 3, 10);
    delay_us(1);
    CS_HIGH();

    v = ((int32_t)rx[0] << 16) | ((int32_t)rx[1] << 8) | (int32_t)rx[2];
    if (v & 0x800000) {
        v -= 0x1000000;
    }
    return v;
}
