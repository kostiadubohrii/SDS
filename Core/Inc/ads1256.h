/*
 * ads1256.h - minimal ADS1256 driver for STM32 HAL (blue 8-channel ADS1256 module)
 *
 * CubeMX setup this driver expects:
 *   SPIx : Full-Duplex Master, Hardware NSS disabled, 8-bit, MSB first,
 *          CPOL = Low, CPHA = 2 Edge (SPI mode 1), baud rate <= 1.9 Mbit/s
 *          (ADS1256 needs SCLK period >= 4 / 7.68 MHz = 521 ns).
 *   GPIO : pin with user label  ADS_CS   -> GPIO_Output, initial level High
 *          pin with user label  ADS_DRDY -> GPIO_Input
 *   CubeMX then generates ADS_CS_Pin / ADS_CS_GPIO_Port etc. in main.h.
 *
 * Values below are from the TI ADS1256 datasheet (SBAS288).
 */
#ifndef ADS1256_H
#define ADS1256_H

#include "main.h"
#include <stdint.h>

/* ---- Registers ---- */
#define ADS_REG_STATUS  0x00   /* ID[7:4] ORDER ACAL BUFEN DRDY */
#define ADS_REG_MUX     0x01   /* PSEL[7:4] NSEL[3:0]          */
#define ADS_REG_ADCON   0x02   /* CLK[6:5] SDCS[4:3] PGA[2:0]   */
#define ADS_REG_DRATE   0x03
#define ADS_REG_IO      0x04

/* ---- Commands ---- */
#define ADS_CMD_WAKEUP  0x00
#define ADS_CMD_RDATA   0x01
#define ADS_CMD_RDATAC  0x03
#define ADS_CMD_SDATAC  0x0F
#define ADS_CMD_RREG    0x10   /* | register address */
#define ADS_CMD_WREG    0x50   /* | register address */
#define ADS_CMD_SELFCAL 0xF0
#define ADS_CMD_SYNC    0xFC
#define ADS_CMD_STANDBY 0xFD
#define ADS_CMD_RESET   0xFE

/* ---- Input multiplexer: positive input p, negative input n ----
 * 0..7 = AIN0..AIN7, 8 = AINCOM.  Geophone on AIN0(+)/AIN1(-): ADS_MUX(0, 1) */
#define ADS_AINCOM      8
#define ADS_MUX(p, n)   ((uint8_t)((((p) & 0x0F) << 4) | ((n) & 0x0F)))

/* ---- PGA gain (ADCON bits 2:0). Full scale = +/- 2*VREF/gain ---- */
typedef enum {
    ADS_PGA_1 = 0, ADS_PGA_2, ADS_PGA_4, ADS_PGA_8,
    ADS_PGA_16, ADS_PGA_32, ADS_PGA_64
} ads_pga_t;

/* ---- Data rate codes (DRATE), 7.68 MHz crystal ---- */
#define ADS_DR_30000    0xF0
#define ADS_DR_15000    0xE0
#define ADS_DR_7500     0xD0
#define ADS_DR_3750     0xC0
#define ADS_DR_2000     0xB0
#define ADS_DR_1000     0xA1
#define ADS_DR_500      0x92
#define ADS_DR_100      0x82
#define ADS_DR_50       0x63
#define ADS_DR_10       0x23

/* Initialise: reset, configure, self-calibrate.
 * Returns 0 on success, -1 if DRDY never goes low after reset
 * (check 5 V supply, DRDY wire, PDWN pin high), -2 if calibration times out. */
int     ADS1256_Init(SPI_HandleTypeDef *hspi, uint8_t mux, ads_pga_t pga,
                     uint8_t drate, int buffer_on);

/* STATUS register. Bits 7:4 are the chip ID: 3 on a working ADS1256.
 * 0 or 15 usually means DOUT is not connected or the SPI mode is wrong. */
uint8_t ADS1256_ReadStatus(void);

uint8_t ADS1256_ReadReg(uint8_t reg);
void    ADS1256_WriteReg(uint8_t reg, uint8_t value);

/* 1 when a new conversion is waiting (DRDY low). */
int     ADS1256_DataReady(void);

/* Waits for DRDY, then reads one conversion.
 * Returns the signed 24-bit code (-8388608 .. 8388607).
 * Volts = code * (2 * VREF / gain) / 8388607. */
int32_t ADS1256_ReadSample(void);

/* Change input pair without re-initialising (SYNC + WAKEUP restarts conversion). */
void    ADS1256_SetMux(uint8_t mux);

/* Switching between input pairs (datasheet "Cycling the ADS1256 Input Multiplexer").
 * Call it as soon as DRDY falls (from the DRDY interrupt). It points the ADC at
 * next_mux and restarts it (WREG MUX, SYNC, WAKEUP), then reads and returns the
 * conversion that just finished, which is still from the previous inputs.
 * The next DRDY comes when the conversion of next_mux is fully settled. */
int32_t ADS1256_SwitchRead(uint8_t next_mux);

#endif /* ADS1256_H */
