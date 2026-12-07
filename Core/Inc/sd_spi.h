/*
 * sd_spi.h - SD / microSD card over SPI, low-level driver for FatFs (STM32 HAL)
 *
 * Board: SD card (Pmod MicroSD or other 3.3 V board) on SPI2 of the NUCLEO-F411RE
 *   CS   -> PB12  (GPIO_Output, user label SD_CS, output level High)
 *                 (any free pin works: the driver only uses the label SD_CS)
 *   MOSI -> PB15  (SPI2_MOSI)  CN10 outer column, 13th from the top
 *   MISO -> PB14  (SPI2_MISO, GPIO Pull-up)  CN10 outer column, 14th
 *   SCK  -> PB13  (SPI2_SCK)   CN10 outer column, 15th
 *   GND  -> GND,  VCC -> 3V3
 *
 * CubeMX settings it expects
 *   SPI2 : Full-Duplex Master, Hardware NSS disabled, 8 bits, MSB first,
 *          CPOL Low, CPHA 1 Edge (SPI mode 0),
 *          prescaler giving <= 400 kbit/s (128 -> 328 kbit/s with a 42 MHz APB1)
 *   FATFS: User-defined. Paste the calls from user_diskio_snippet.c into user_diskio.c.
 *
 * The card starts at the slow rate (the SD standard requires <= 400 kHz while
 * it is being identified), then the driver switches to SD_FAST_PRESCALER.
 */
#ifndef SD_SPI_H
#define SD_SPI_H

#include "main.h"
#include "ff.h"
#include "diskio.h"

/* SPI handle CubeMX made for the card */
#define SD_SPI_HANDLE       hspi2

/* Prescalers for the two speeds. SPI2 runs from APB1 = 42 MHz
 * (SPI1 from APB2 = 84 MHz would need double these values: 256 and 16).
 * 128 -> 328 kHz for start-up, 8 -> 5.25 MHz for data.
 * If writes fail with long jumper wires, try SPI_BAUDRATEPRESCALER_16 (2.6 MHz).
 * With a 24 MHz logic analyser, use SPI_BAUDRATEPRESCALER_32 (1.3 MHz) while debugging. */
#define SD_SLOW_PRESCALER   SPI_BAUDRATEPRESCALER_128
#define SD_FAST_PRESCALER   SPI_BAUDRATEPRESCALER_8

DSTATUS SD_Init(void);
DSTATUS SD_Status(void);
DRESULT SD_Read(BYTE *buff, DWORD sector, UINT count);
DRESULT SD_Write(const BYTE *buff, DWORD sector, UINT count);
DRESULT SD_Ioctl(BYTE cmd, void *buff);

/* Mark the card as not started (reads/writes refuse until SD_Init() runs again).
 * Call this after a card error (for example the card was pulled out).
 * Note: CubeMX's diskio.c calls SD_Init() only once per reset, so to restart
 * the card call SD_Init() yourself before f_mount() (sdtest.c and geolog.c do). */
void    SD_ForceReinit(void);

/* What the card answered during the last start-up attempt (for finding wiring faults).
 *   cmd0   : 0x01 = card answered,  0xFF = no answer at all,  0x00 = MISO stuck low
 *   cmd8   : 0x01 = modern card (SDHC/SDXC), 0x05 = old card
 *   echo   : 0xAA = card echoed the test pattern correctly
 *   acmd41 : 0x00 = card finished starting up, 0x01 = still starting
 *   type   : 0 = failed, non-zero = card ready */
typedef struct {
    uint8_t cmd0, cmd8, echo, acmd41, type;
} SD_InitInfo;
SD_InitInfo SD_LastInit(void);

/* SPI self-test with no card selected (CS high): sends tx[], returns what came back on MISO. */
void SD_SpiCheck(const uint8_t *tx, uint8_t *rx, unsigned n);

#endif /* SD_SPI_H */
