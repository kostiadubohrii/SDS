/*
 * sdtest.c - minimal microSD test, no ADC needed.
 *
 * Press the blue button (B1):
 *   1. the card is started over SPI2 and the FAT32 file system is opened
 *   2. an empty file TEST0001.CSV is created (TEST0002.CSV next time, and so on)
 *   3. the card is closed again, so you can take it out straight away
 * Every step is reported on the ST-LINK serial port (PuTTY: COM3, 921600).
 *
 * Needs: sd_spi.c / sd_spi.h (SD driver), the FatFs set-up in CubeMX
 * (User-defined, user_diskio.c filled in), and the B1 button on PC13.
 * The ADC is not used at all.
 */
#include "sdtest.h"
#include "fatfs.h"
#include "sd_spi.h"
#include <stdarg.h>
#include <stdio.h>

#define SDTEST_UART        huart2
#define SDTEST_WRITE_LINE  0     /* 1 = also write one line of text into the file */

extern UART_HandleTypeDef SDTEST_UART;

static void say(const char *fmt, ...)
{
    char b[200];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(b, sizeof b, fmt, ap);
    va_end(ap);
    if (n < 0) return;
    if (n >= (int)sizeof b) n = (int)sizeof b - 1;
    HAL_UART_Transmit(&SDTEST_UART, (uint8_t *)b, (uint16_t)n, 100);
}

static const char *fr_text(FRESULT r)
{
    switch (r) {
    case FR_OK:              return "OK";
    case FR_DISK_ERR:        return "disk error (card stopped answering)";
    case FR_NOT_READY:       return "card not ready (did not start up)";
    case FR_NO_FILE:         return "file not found";
    case FR_NO_PATH:         return "folder not found";
    case FR_INVALID_NAME:    return "invalid file name";
    case FR_DENIED:          return "access denied or card full";
    case FR_EXIST:           return "file already exists";
    case FR_WRITE_PROTECTED: return "card is write-protected";
    case FR_NO_FILESYSTEM:   return "no FAT file system (reformat as FAT32)";
    default:                 return "other FatFs error";
    }
}

/* Explain why the card did not start, from its replies during start-up. */
static void explain_start_failure(FRESULT r)
{
    SD_InitInfo d = SD_LastInit();
    say("#   card replies: CMD0=0x%02X CMD8=0x%02X echo=0x%02X ACMD41=0x%02X\r\n",
        d.cmd0, d.cmd8, d.echo, d.acmd41);
    if (r == FR_NO_FILESYSTEM) {
        say("#   -> wiring is fine, but the card is not FAT32. Reformat it.\r\n");
    } else if (d.type != 0) {
        say("#   -> card started fine, but reading it failed. Check the wires are firm,\r\n"
            "#      or try SD_FAST_PRESCALER 16 in sd_spi.h.\r\n");
    } else if (d.cmd0 == 0x00) {
        say("#   -> MISO stuck at 0 V: card not powered, MISO wire not on the pin set as MISO\r\n"
            "#      in CubeMX, or MISO touching GND. Check the SPI check line above.\r\n");
    } else if (d.cmd0 == 0xFF) {
        say("#   -> no answer at all: check the card's power, and that CS, SCK and MOSI\r\n"
            "#      reach the card (CS = SD_CS/PB12, SCK = PB13, MOSI = PB15).\r\n");
    } else if (d.cmd0 != 0x01) {
        say("#   -> garbled answer: check SCK and MOSI, and SPI2 = CPOL Low, CPHA 1 Edge.\r\n");
    } else {
        say("#   -> card answered but did not finish starting. Send these numbers to Claude.\r\n");
    }
}

static void make_file(void)
{
    static FILINFO fno;
    char name[16];
    FRESULT r;
    unsigned n;
    DWORD sectors = 0;

    {   /* 1. SPI check with no card selected */
        static const uint8_t tx[6] = { 0x55, 0xAA, 0x0F, 0xF0, 0x00, 0xFF };
        uint8_t rx[6];
        int same = 1, ff = 1, zero = 1;
        SD_SpiCheck(tx, rx, 6);
        for (int i = 0; i < 6; i++) {
            if (rx[i] != tx[i]) same = 0;
            if (rx[i] != 0xFF)  ff = 0;
            if (rx[i] != 0x00)  zero = 0;
        }
        say("\r\n# SPI check, CS high: sent 55 AA 0F F0 00 FF, got %02X %02X %02X %02X %02X %02X\r\n",
            rx[0], rx[1], rx[2], rx[3], rx[4], rx[5]);
        if (same)      say("#   -> got back what was sent: MOSI is joined to MISO (loopback jumper). SPI and driver OK.\r\n");
        else if (ff)   say("#   -> MISO idles high (3.3 V), as it should with the card not selected.\r\n");
        else if (zero) say("#   -> MISO reads 0 V with no card selected: it is held low, floating without a pull-up, or not the pin set as MISO in CubeMX.\r\n");
        else           say("#   -> random values: MISO is floating (not connected, or no pull-up on the MISO pin).\r\n");
    }

    say("# starting the card...\r\n");
    /* Start the card here, every time. CubeMX's diskio.c only calls the
     * driver's start-up once per reset, so f_mount() alone cannot restart it. */
    if (SD_Init() & STA_NOINIT) {
        say("# FAILED to start the card\r\n");
        explain_start_failure(FR_NOT_READY);
        return;
    }
    r = f_mount(&USERFatFS, USERPath, 1);
    if (r != FR_OK) {
        say("# FAILED to open the card: %s (FatFs error %d)\r\n", fr_text(r), (int)r);
        explain_start_failure(r);
        return;
    }

    SD_Ioctl(GET_SECTOR_COUNT, &sectors);
    say("# card OK: %lu MB, file system %s\r\n",
        (unsigned long)(sectors / 2048u),
        USERFatFS.fs_type == FS_FAT32 ? "FAT32" :
        USERFatFS.fs_type == FS_FAT16 ? "FAT16" :
        USERFatFS.fs_type == FS_FAT12 ? "FAT12" : "other");

    for (n = 1; n <= 9999; n++) {             /* first unused name */
        snprintf(name, sizeof name, "TEST%04u.CSV", n);
        r = f_stat(name, &fno);
        if (r == FR_NO_FILE) break;
        if (r != FR_OK) {
            say("# FAILED to read the folder: %s (FatFs error %d)\r\n", fr_text(r), (int)r);
            goto done;
        }
    }

    r = f_open(&USERFile, name, FA_CREATE_NEW | FA_WRITE);
    if (r != FR_OK) {
        say("# FAILED to create %s: %s (FatFs error %d)\r\n", name, fr_text(r), (int)r);
        goto done;
    }
#if SDTEST_WRITE_LINE
    {
        static const char line[] = "sample,code,microvolts\n";
        UINT bw;
        r = f_write(&USERFile, line, sizeof line - 1, &bw);
        if (r != FR_OK || bw != sizeof line - 1) {
            say("# FAILED to write into %s: %s (FatFs error %d)\r\n", name, fr_text(r), (int)r);
        }
    }
#endif
    r = f_close(&USERFile);
    if (r != FR_OK) {
        say("# FAILED to close %s: %s (FatFs error %d)\r\n", name, fr_text(r), (int)r);
        goto done;
    }
    say("# SUCCESS: created %s. Press again for another, or take the card out.\r\n", name);

done:
    f_mount(0, USERPath, 0);                  /* card can be removed now */
}

void SDTest_Init(void)
{
    say("\r\n# SD card test (no ADC). Press the blue button to create an empty CSV file.\r\n");
}

void SDTest_Task(void)
{
    if (HAL_GPIO_ReadPin(B1_GPIO_Port, B1_Pin) != GPIO_PIN_RESET) return;   /* B1 reads 0 when pressed */
    HAL_Delay(30);                                                          /* debounce */
    if (HAL_GPIO_ReadPin(B1_GPIO_Port, B1_Pin) != GPIO_PIN_RESET) return;

    make_file();

    while (HAL_GPIO_ReadPin(B1_GPIO_Port, B1_Pin) == GPIO_PIN_RESET) {       /* wait for release */
        HAL_Delay(10);
    }
    HAL_Delay(30);
}
