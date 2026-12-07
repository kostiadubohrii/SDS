/*
 * sd_spi.c - SD / microSD card over SPI for FatFs (STM32 HAL)
 * See sd_spi.h for wiring and CubeMX settings.
 *
 * Based on the standard SD-card SPI-mode sequence (SD Physical Layer
 * Simplified Specification, SPI mode) as used in ChaN's generic FatFs
 * MMC/SDC drivers: CMD0 -> CMD8 -> ACMD41 -> CMD58, 512-byte blocks,
 * CMD17/18 to read, CMD24/25 to write.
 */
#include "sd_spi.h"

extern SPI_HandleTypeDef SD_SPI_HANDLE;

/* ---- SD commands (0x80 = application command, sent after CMD55) ---- */
#define CMD0    (0)            /* GO_IDLE_STATE */
#define CMD1    (1)            /* SEND_OP_COND (MMC) */
#define ACMD41  (0x80 + 41)    /* SEND_OP_COND (SDC) */
#define CMD8    (8)            /* SEND_IF_COND */
#define CMD9    (9)            /* SEND_CSD */
#define CMD12   (12)           /* STOP_TRANSMISSION */
#define CMD16   (16)           /* SET_BLOCKLEN */
#define CMD17   (17)           /* READ_SINGLE_BLOCK */
#define CMD18   (18)           /* READ_MULTIPLE_BLOCK */
#define ACMD23  (0x80 + 23)    /* SET_WR_BLK_ERASE_COUNT (SDC) */
#define CMD24   (24)           /* WRITE_BLOCK */
#define CMD25   (25)           /* WRITE_MULTIPLE_BLOCK */
#define CMD55   (55)           /* APP_CMD */
#define CMD58   (58)           /* READ_OCR */

/* ---- card type flags ---- */
#define CT_MMC    0x01
#define CT_SD1    0x02
#define CT_SD2    0x04
#define CT_BLOCK  0x08         /* block addressing (SDHC / SDXC) */

static volatile DSTATUS Stat = STA_NOINIT;
static BYTE card_type;
static BYTE sel_failed;                  /* set when the card never stopped looking busy */

/* ---------------- low level SPI ---------------- */

static inline void cs_low(void)  { HAL_GPIO_WritePin(SD_CS_GPIO_Port, SD_CS_Pin, GPIO_PIN_RESET); }
static inline void cs_high(void) { HAL_GPIO_WritePin(SD_CS_GPIO_Port, SD_CS_Pin, GPIO_PIN_SET); }

/* Send one byte and return the byte received at the same time.
 * Direct register access: much faster than HAL_SPI_TransmitReceive per byte. */
static BYTE xchg(BYTE d)
{
    SPI_TypeDef *s = SD_SPI_HANDLE.Instance;
    while (!(s->SR & SPI_SR_TXE)) { }
    *(__IO uint8_t *)&s->DR = d;
    while (!(s->SR & SPI_SR_RXNE)) { }
    return *(__IO uint8_t *)&s->DR;
}

static void set_prescaler(uint32_t presc)
{
    SPI_TypeDef *s = SD_SPI_HANDLE.Instance;
    __HAL_SPI_DISABLE(&SD_SPI_HANDLE);
    MODIFY_REG(s->CR1, SPI_CR1_BR, presc);
    __HAL_SPI_ENABLE(&SD_SPI_HANDLE);
}

/* Wait until the card stops signalling "busy" (it returns 0xFF when ready). */
static int wait_ready(uint32_t timeout_ms)
{
    uint32_t t0 = HAL_GetTick();
    do {
        if (xchg(0xFF) == 0xFF) {
            return 1;
        }
    } while (HAL_GetTick() - t0 < timeout_ms);
    return 0;
}

static void card_deselect(void)
{
    cs_high();
    xchg(0xFF);          /* extra clocks so the card lets go of MISO */
}

static int card_select(void)
{
    cs_low();
    xchg(0xFF);
    if (wait_ready(500)) {
        return 1;
    }
    card_deselect();
    return 0;
}

/* Receive one data block (512 bytes, or 16 for the CSD register). */
static int rcvr_datablock(BYTE *buff, UINT btr)
{
    BYTE token;
    uint32_t t0 = HAL_GetTick();
    do {
        token = xchg(0xFF);
    } while (token == 0xFF && HAL_GetTick() - t0 < 200);
    if (token != 0xFE) {
        return 0;        /* no data start token */
    }
    while (btr--) {
        *buff++ = xchg(0xFF);
    }
    xchg(0xFF);          /* discard the 2-byte CRC */
    xchg(0xFF);
    return 1;
}

/* Send one 512-byte block. token: 0xFE single block, 0xFC multi-block,
 * 0xFD stop multi-block (no data). Busy waits allow for the SD write timeout
 * (up to 500 ms for SDHC/SDXC). */
static int xmit_datablock(const BYTE *buff, BYTE token)
{
    if (!wait_ready(1000)) {
        return 0;
    }
    xchg(token);
    if (token != 0xFD) {
        for (UINT i = 0; i < 512; i++) {
            xchg(buff[i]);
        }
        xchg(0xFF);      /* dummy CRC */
        xchg(0xFF);
        if ((xchg(0xFF) & 0x1F) != 0x05) {
            return 0;    /* card rejected the data */
        }
    }
    return 1;
}

/* Send a command; returns the card's R1 response (0x00 = OK, 0x01 = idle). */
static BYTE send_cmd(BYTE cmd, DWORD arg)
{
    BYTE n, res;

    if (cmd & 0x80) {                    /* application command: CMD55 first */
        cmd &= 0x7F;
        res = send_cmd(CMD55, 0);
        if (res > 1) {
            return res;
        }
    }
    if (cmd == CMD0) {
        /* The card is not in SPI mode yet, so it does not drive MISO and the
         * line may float low. A card that has not started cannot be busy,
         * so select it and send CMD0 without waiting for "ready". */
        card_deselect();
        cs_low();
        xchg(0xFF);
    } else if (cmd != CMD12) {
        card_deselect();
        if (!card_select()) {
            sel_failed = 1;              /* MISO held low for 500 ms */
            return 0xFF;
        }
    }
    xchg((BYTE)(0x40 | cmd));
    xchg((BYTE)(arg >> 24));
    xchg((BYTE)(arg >> 16));
    xchg((BYTE)(arg >> 8));
    xchg((BYTE)arg);
    n = 0x01;                            /* dummy CRC + stop bit */
    if (cmd == CMD0) n = 0x95;           /* real CRC needed for CMD0(0) */
    if (cmd == CMD8) n = 0x87;           /* and for CMD8(0x1AA) */
    xchg(n);
    if (cmd == CMD12) {
        xchg(0xFF);                      /* skip a stuff byte */
    }
    n = 10;                              /* response comes within 10 bytes */
    do {
        res = xchg(0xFF);
    } while ((res & 0x80) && --n);
    return res;
}

/* ---------------- FatFs disk functions ---------------- */

/* SPI self-test with no card involved. CS stays high, so no card is selected.
 * With a jumper from MOSI to MISO every byte sent must come straight back;
 * with a card board connected, an idle MISO must read 0xFF (pull-up). */
void SD_SpiCheck(const uint8_t *tx, uint8_t *rx, unsigned n)
{
    set_prescaler(SD_SLOW_PRESCALER);
    cs_high();
    for (unsigned i = 0; i < n; i++) {
        rx[i] = xchg(tx[i]);
    }
}

/* Replies the card gave during the last SD_Init(), for diagnosing wiring. */
static SD_InitInfo dbg = { 0xFF, 0xFF, 0xFF, 0xFF, 0 };

SD_InitInfo SD_LastInit(void)
{
    return dbg;
}

void SD_ForceReinit(void)
{
    Stat = STA_NOINIT;
    card_type = 0;
}

DSTATUS SD_Status(void)
{
    return Stat;
}

DSTATUS SD_Init(void)
{
    BYTE n, cmd, ty = 0, ocr[4];
    uint32_t t0;
    int ready;

    set_prescaler(SD_SLOW_PRESCALER);
    cs_high();
    HAL_Delay(10);
    for (n = 0; n < 10; n++) {
        xchg(0xFF);                      /* >= 74 clocks with CS high */
    }

    dbg.cmd0 = dbg.cmd8 = dbg.echo = dbg.acmd41 = 0xFF;
    dbg.type = 0;
    sel_failed = 0;

    for (n = 0; n < 5; n++) {
        dbg.cmd0 = send_cmd(CMD0, 0);
        if (dbg.cmd0 == 1) break;
        HAL_Delay(10);                   /* some cards need CMD0 more than once */
    }
    if (dbg.cmd0 == 0xFF && sel_failed) {
        dbg.cmd0 = 0x00;                 /* report "MISO stuck low" rather than "no answer" */
    }
    if (n < 5) {
        t0 = HAL_GetTick();
        dbg.cmd8 = send_cmd(CMD8, 0x1AA);
        if (dbg.cmd8 == 1) {                                  /* SD version 2 */
            for (n = 0; n < 4; n++) ocr[n] = xchg(0xFF);
            dbg.echo = ocr[3];
            if (ocr[2] == 0x01 && ocr[3] == 0xAA) {           /* card works at 2.7-3.6 V */
                ready = 0;
                while (HAL_GetTick() - t0 < 1000) {           /* leave idle state */
                    dbg.acmd41 = send_cmd(ACMD41, 1UL << 30);
                    if (dbg.acmd41 == 0) { ready = 1; break; }
                }
                if (ready && send_cmd(CMD58, 0) == 0) {       /* read OCR: block addressing? */
                    for (n = 0; n < 4; n++) ocr[n] = xchg(0xFF);
                    ty = (ocr[0] & 0x40) ? (CT_SD2 | CT_BLOCK) : CT_SD2;
                }
            }
        } else {                                              /* SD version 1 or MMC */
            if (send_cmd(ACMD41, 0) <= 1) { ty = CT_SD1; cmd = ACMD41; }
            else                          { ty = CT_MMC; cmd = CMD1; }
            ready = 0;
            while (HAL_GetTick() - t0 < 1000) {
                if (send_cmd(cmd, 0) == 0) { ready = 1; break; }
            }
            if (!ready || send_cmd(CMD16, 512) != 0) {
                ty = 0;
            }
        }
    }
    card_type = ty;
    dbg.type = ty;
    card_deselect();

    if (ty) {
        set_prescaler(SD_FAST_PRESCALER);
        Stat &= (DSTATUS)~STA_NOINIT;
    } else {
        Stat = STA_NOINIT;
    }
    return Stat;
}

DRESULT SD_Read(BYTE *buff, DWORD sector, UINT count)
{
    if (!count) return RES_PARERR;
    if (Stat & STA_NOINIT) return RES_NOTRDY;
    if (!(card_type & CT_BLOCK)) sector *= 512;   /* old cards use byte addresses */

    if (count == 1) {
        if (send_cmd(CMD17, sector) == 0 && rcvr_datablock(buff, 512)) {
            count = 0;
        }
    } else {
        if (send_cmd(CMD18, sector) == 0) {
            do {
                if (!rcvr_datablock(buff, 512)) break;
                buff += 512;
            } while (--count);
            send_cmd(CMD12, 0);
        }
    }
    card_deselect();
    return count ? RES_ERROR : RES_OK;
}

DRESULT SD_Write(const BYTE *buff, DWORD sector, UINT count)
{
    if (!count) return RES_PARERR;
    if (Stat & STA_NOINIT) return RES_NOTRDY;
    if (!(card_type & CT_BLOCK)) sector *= 512;

    if (count == 1) {
        if (send_cmd(CMD24, sector) == 0 && xmit_datablock(buff, 0xFE)) {
            count = 0;
        }
    } else {
        if (card_type & (CT_SD1 | CT_SD2)) {
            send_cmd(ACMD23, count);                  /* tell the card how many blocks follow */
        }
        if (send_cmd(CMD25, sector) == 0) {
            do {
                if (!xmit_datablock(buff, 0xFC)) break;
                buff += 512;
            } while (--count);
            if (!xmit_datablock(0, 0xFD)) {           /* stop token */
                count = 1;
            }
        }
    }
    card_deselect();
    return count ? RES_ERROR : RES_OK;
}

DRESULT SD_Ioctl(BYTE cmd, void *buff)
{
    DRESULT res = RES_ERROR;
    BYTE n, csd[16];
    DWORD csize;

    if (Stat & STA_NOINIT) return RES_NOTRDY;

    switch (cmd) {
    case CTRL_SYNC:                       /* wait until the card has finished writing */
        if (card_select()) res = RES_OK;
        break;

    case GET_SECTOR_COUNT:                /* card size in 512-byte sectors */
        if (send_cmd(CMD9, 0) == 0 && rcvr_datablock(csd, 16)) {
            if ((csd[0] >> 6) == 1) {     /* CSD version 2 (SDHC / SDXC) */
                csize = csd[9] + ((DWORD)csd[8] << 8) + ((DWORD)(csd[7] & 63) << 16) + 1;
                *(DWORD *)buff = csize << 10;
            } else {                      /* CSD version 1 (SDSC / MMC) */
                n = (BYTE)((csd[5] & 15) + ((csd[10] & 128) >> 7) + ((csd[9] & 3) << 1) + 2);
                csize = (csd[8] >> 6) + ((DWORD)csd[7] << 2) + ((DWORD)(csd[6] & 3) << 10) + 1;
                *(DWORD *)buff = csize << (n - 9);
            }
            res = RES_OK;
        }
        break;

    case GET_SECTOR_SIZE:
        *(WORD *)buff = 512;
        res = RES_OK;
        break;

    case GET_BLOCK_SIZE:                  /* erase block size, 1 = unknown */
        *(DWORD *)buff = 1;
        res = RES_OK;
        break;

    default:
        res = RES_PARERR;
        break;
    }
    card_deselect();
    return res;
}
