/*
 * ads1115.h - TI ADS1115 16-bit ADC on I2C (DFRobot Gravity DFR0553 board)
 *
 * A timer interrupt starts one single-shot conversion per tick and reads the
 * one before it, all with interrupt-driven I2C, so the main loop is never held up.
 * Why not continuous mode: the chip's own clock is only +-10 % accurate and the
 * DFRobot board leaves the ALERT/RDY pin unconnected, so the sample rate would
 * be unknown and drift. With a timer the rate is the STM32's.
 */
#ifndef ADS1115_H
#define ADS1115_H

#include "main.h"

#ifdef HAL_I2C_MODULE_ENABLED

/* Config register fields (TI datasheet SBAS444, Config register) */
#define ADS1115_MUX_0_1     0x0000u   /* AIN0(+) - AIN1(-) */
#define ADS1115_MUX_0_3     0x1000u
#define ADS1115_MUX_1_3     0x2000u
#define ADS1115_MUX_2_3     0x3000u
#define ADS1115_MUX_0_GND   0x4000u
#define ADS1115_MUX_1_GND   0x5000u
#define ADS1115_MUX_2_GND   0x6000u
#define ADS1115_MUX_3_GND   0x7000u

#define ADS1115_PGA_6144    0x0000u   /* +-6.144 V */
#define ADS1115_PGA_4096    0x0200u   /* +-4.096 V */
#define ADS1115_PGA_2048    0x0400u   /* +-2.048 V */
#define ADS1115_PGA_1024    0x0600u   /* +-1.024 V */
#define ADS1115_PGA_512     0x0800u   /* +-0.512 V */
#define ADS1115_PGA_256     0x0A00u   /* +-0.256 V */

#define ADS1115_DR_8        0x0000u   /* samples/s of one conversion */
#define ADS1115_DR_16       0x0020u
#define ADS1115_DR_32       0x0040u
#define ADS1115_DR_64       0x0060u
#define ADS1115_DR_128      0x0080u
#define ADS1115_DR_250      0x00A0u
#define ADS1115_DR_475      0x00C0u
#define ADS1115_DR_860      0x00E0u   /* one conversion takes about 1.2 ms */

/* The I2C pins, used to free a stuck bus at start-up. Must match CubeMX. */
#ifndef ADS1115_SCL_PORT
#define ADS1115_SCL_PORT    GPIOB
#define ADS1115_SCL_PIN     GPIO_PIN_8     /* Arduino D15 */
#define ADS1115_SDA_PORT    GPIOB
#define ADS1115_SDA_PIN     GPIO_PIN_9     /* Arduino D14 */
#endif

/* ADS1115_Init results */
#define ADS1115_OK           0
#define ADS1115_NO_ANSWER   -1   /* nothing answered at 0x48..0x4B */
#define ADS1115_BAD_CONFIG  -2   /* something answered, but the config did not read back */
#define ADS1115_I2C_ERROR   -3   /* a register read or write failed */

typedef struct {
    uint8_t  addr;      /* 7-bit address found (0 = none) */
    uint16_t config;    /* config register as read back */
    uint16_t expect;    /* what it should read */
    uint32_t conv_us;   /* one conversion, measured (a little high: includes one poll) */
    uint32_t xfer_us;   /* I2C time per sample: read the result + start the next */
    uint8_t  scl, sda;  /* line levels at start-up, 1 = high (as they should be) */
    uint8_t  freed;     /* 1 = SDA was stuck low and had to be clocked free */
    uint8_t  pins_ok;   /* 1 = the pins above are set to I2C */
} ADS1115_Info;

/* Gets every sample, in interrupt context: the code (-32768..32767) and how
 * many sample periods were lost just before it (normally 0). */
typedef void (*ADS1115_Sink)(int32_t code, uint32_t skipped);

/* Free the bus, find the chip (0x48..0x4B), write the config (single-shot,
 * comparator off), read it back and time one conversion. Blocking: call once
 * from main() after the MX_..._Init() calls. */
int ADS1115_Init(I2C_HandleTypeDef *hi2c, uint16_t mux, uint16_t pga, uint16_t dr);
const ADS1115_Info *ADS1115_GetInfo(void);

/* Send samples to sink from now on; call ADS1115_OnTick() from a timer
 * interrupt at the sample rate. */
void ADS1115_Start(ADS1115_Sink sink);
void ADS1115_OnTick(void);

/* Call from the main loop: restarts the I2C if the bus has been stuck for 0.1 s. */
void ADS1115_Service(void);

/* I2C errors + ticks that found the bus still busy (each one costs a sample) */
uint32_t ADS1115_Errors(void);
uint32_t ADS1115_Restarts(void);
uint32_t ADS1115_Ticks(void);     /* timer ticks seen since ADS1115_Start */
uint32_t ADS1115_Samples(void);   /* samples delivered since ADS1115_Start */

#endif /* HAL_I2C_MODULE_ENABLED */
#endif /* ADS1115_H */
