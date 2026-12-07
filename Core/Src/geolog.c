/*
 * geolog.c - log one SM-24 geophone (ADS1256) to CSV files on a microSD card
 *
 * WHAT IT DOES
 *   - Every power-on or reset starts a new SESSION. Files go in the folder
 *     GEOLOG on the card; the folder is created if it is not there.
 *         GEOLOG/S0001_00.CSV   session 1, part 0
 *         GEOLOG/S0001_01.CSV   session 1, part 1 (after one hour)
 *         GEOLOG/S0002_00.CSV   next power-on
 *     Names are 8.3 (8 letters, dot, 3), so they work with long file names
 *     on or off in CubeMX. After part 99 (about 4 days) the next session starts.
 *     The session number is one higher than the highest already in GEOLOG.
 *     A new part starts every hour (PART_SECONDS) so files stay a manageable
 *     size (about 80-90 MB per hour) and far below FAT32's 4 GB file limit.
 *   - Logs until the power is switched off. Everything is saved to the card
 *     every 2 s (SYNC_MS), so a power cut loses at most the last ~2 s.
 *   - Blue button (B1): writes the rest, closes the file, and stops.
 *     Safe to power off. Press the black RESET button for a new session.
 *   - If the card fails or is pulled out, it keeps retrying every second and
 *     carries on in a new part of the same session.
 *   - Status messages (lines starting '#') go to the laptop through the
 *     ST-LINK serial port. With UART_MIRROR 1 every sample is sent too, in the
 *     same ">adc:" format as before, so plot_geophone.py still shows it live.
 *   - Optional LED: give any free GPIO_Output pin the user label LOG_LED.
 *     Slow blink = logging, fast blink = problem, steady = stopped, safe to unplug.
 *
 * CSV FORMAT (one row per sample, 1000 rows per second)
 *     sample,code,microvolts
 *     # settings ...                    <- comment lines start with '#'
 *     0,-1532,-14.267
 *   sample     = sample number since logging started. A jump means samples were lost.
 *   code       = raw 24-bit ADC value
 *   microvolts = geophone voltage = code * (2 * VREF / gain) / 8388607
 *   Same columns as plot_geophone.py --csv, so envelope_spectrum.py --csv works.
 *
 * HOW SAMPLES FLOW
 *   DRDY interrupt every 1 ms -> read ADS1256 -> ring buffer (4 s deep)
 *   main loop -> CSV text -> 8 KB blocks -> f_write
 *   The ring buffer rides out the pauses (up to a few hundred ms) while the
 *   card is busy, so no samples are lost while writing.
 *
 * CUBEMX CHANGES NEEDED (on top of SPI1/ADS1256 and SPI2/SD already set up)
 *   1. ADS_DRDY pin: change GPIO_Input to GPIO_EXTIx (x = the pin number),
 *      GPIO mode "External Interrupt Mode with Falling edge trigger detection".
 *      NVIC tab: tick "EXTI line[...] interrupt".
 *   2. Project Manager > Linker Settings: Minimum Stack Size 0x1000.
 *   3. FATFS: User-defined, USE_LFN = static buffer on the BSS (done), and
 *      paste user_diskio_snippet.c into user_diskio.c.
 *   4. USART2 baud rate 921600 (as before).
 *   5. Optional card detect: PB1 (Pmod pin 9) as GPIO_Input, Pull-up,
 *      user label SD_CD. Then the logger skips an empty slot and stops
 *      writing the moment the card is pulled out.
 *   Format the card as FAT32 (64 GB cards come as exFAT: use Rufus or guiformat).
 */
#include "geolog.h"
#include "ads1256.h"
#include "fatfs.h"
#include "sd_spi.h"
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

/* ======================= settings ======================= */
#define GEO_MUX          ADS_MUX(0, 1)  /* geophone on AIN0(+) / AIN1(-)          */
#define GEO_INPUTS_TEXT  "AIN0-AIN1"    /* for the file header                   */
#define GEO_PGA          ADS_PGA_64
#define GEO_GAIN         64u            /* must match GEO_PGA                    */
#define GEO_DRATE        ADS_DR_1000
#define GEO_RATE_SPS     1000u          /* must match GEO_DRATE                  */
#define GEO_BUFFER_ON    1              /* 1 needs AIN1 biased at about 1.65 V   */
#define GEO_VREF_MV      2500u
#define GEO_SENS_TEXT    "20.9"         /* SM-24 with 1 kOhm shunt, V/(m/s)      */

#define LOG_DIR          "GEOLOG"
#define PART_SECONDS     3600u          /* new file every hour                   */
#define SYNC_MS          2000u          /* save to the card every 2 s            */
#define STATUS_MS        10000u         /* status line to the laptop every 10 s  */
#define RETRY_MS         1000u          /* retry a missing / failed card         */
#define UART_MIRROR      1              /* 1 = also stream every sample (921600 Bd) */
#define LOG_UART         huart2         /* ST-LINK virtual COM port              */

/* Card-detect switch (optional): Pmod pin 9 -> a GPIO_Input with pull-up,
 * user label SD_CD. Set the level the pin reads WHEN A CARD IS IN.
 * The start-up message prints the level, so you can check it. */
#define SD_CD_PRESENT_LEVEL  GPIO_PIN_RESET

#define RING_N           4096u          /* samples held while the card is busy (power of 2) */
#define TXT_N            8192u          /* bytes per f_write                     */
/* ======================================================== */

#define PART_ROWS   ((uint32_t)PART_SECONDS * GEO_RATE_SPS)
#define NV_FULL     (2ull * GEO_VREF_MV * 1000000ull / GEO_GAIN)  /* full scale in nV: 78 125 000 */

#if (RING_N & (RING_N - 1u)) != 0
#error "RING_N must be a power of 2"
#endif

extern UART_HandleTypeDef LOG_UART;

typedef struct {
    uint32_t idx;      /* sample number (low 32 bits) */
    int32_t  code;     /* ADC code */
} sample_t;

/* ---- shared with the interrupt ---- */
static sample_t          ring[RING_N];
static volatile uint32_t r_head;      /* written only by the interrupt */
static volatile uint32_t r_tail;      /* written only by the main loop */
static volatile uint32_t g_index;     /* samples taken */
static volatile uint32_t g_dropped;   /* samples lost because the ring was full */
static volatile uint8_t  g_armed;     /* 1 = interrupt reads the ADC */

/* ---- main loop only ---- */
typedef enum { ST_NO_ADC, ST_WAIT_CARD, ST_RUN, ST_STOPPED } state_t;

static state_t  state = ST_NO_ADC;
static char     txt[TXT_N];
static uint32_t txt_len;
static int      file_open;
static int      card_full;
static uint32_t session, part, part_rows;
static uint32_t idx_hi, idx_last_lo;  /* extends the sample number past 2^32 */
static uint32_t t_sync, t_status, t_retry;
static char     path[40];

/* ---------------- serial messages ---------------- */

static void msg(const char *fmt, ...)
{
    char b[160];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(b, sizeof b, fmt, ap);
    va_end(ap);
    if (n < 0) return;
    if (n >= (int)sizeof b) n = (int)sizeof b - 1;
    HAL_UART_Transmit(&LOG_UART, (uint8_t *)b, (uint16_t)n, 50);
}

/* ---------------- number to text (fast, no printf) ---------------- */

static char *put_u32(char *p, uint32_t v)
{
    char t[10];
    int n = 0;
    do { t[n++] = (char)('0' + v % 10u); v /= 10u; } while (v);
    while (n) *p++ = t[--n];
    return p;
}

static char *put_u64(char *p, uint64_t v)
{
    if (v <= 0xFFFFFFFFull) return put_u32(p, (uint32_t)v);
    char t[20];
    int n = 0;
    do { t[n++] = (char)('0' + (unsigned)(v % 10u)); v /= 10u; } while (v);
    while (n) *p++ = t[--n];
    return p;
}

static char *put_i32(char *p, int32_t v)
{
    if (v < 0) {
        *p++ = '-';
        return put_u32(p, (uint32_t)(-(int64_t)v));
    }
    return put_u32(p, (uint32_t)v);
}

/* microvolts with 3 decimals (nanovolt steps), from the raw code */
static char *put_uv(char *p, int32_t code)
{
    int64_t nv = ((int64_t)code * (int64_t)NV_FULL) / 8388607;
    if (nv < 0) { *p++ = '-'; nv = -nv; }
    p = put_u32(p, (uint32_t)(nv / 1000));
    uint32_t f = (uint32_t)(nv % 1000);
    *p++ = '.';
    *p++ = (char)('0' + f / 100u);
    *p++ = (char)('0' + (f / 10u) % 10u);
    *p++ = (char)('0' + f % 10u);
    return p;
}

/* ---------------- interrupt: one sample every 1 ms ---------------- */

void Logger_OnDrdy(void)
{
    if (!g_armed) return;
    int32_t code = ADS1256_ReadSample();     /* DRDY is already low: reads at once */
    uint32_t h = r_head;
    if (h - r_tail < RING_N) {
        sample_t *s = &ring[h & (RING_N - 1u)];
        s->idx  = g_index;
        s->code = code;
        __DMB();                             /* sample stored before head moves */
        r_head = h + 1u;
    } else {
        g_dropped++;
    }
    g_index++;
}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    if (GPIO_Pin == ADS_DRDY_Pin) {
        Logger_OnDrdy();
    }
}

/* ---------------- text buffer -> card ---------------- */

static FRESULT txt_flush(void)
{
    UINT bw = 0;
    FRESULT r;
    if (!txt_len) return FR_OK;
    r = f_write(&USERFile, txt, txt_len, &bw);
    if (r == FR_OK && bw < txt_len) {        /* FatFs reports a full card this way */
        card_full = 1;
        r = FR_DENIED;
    }
    txt_len = 0;
    return r;
}

static FRESULT txt_put(const char *s, uint32_t n)
{
    while (n) {
        uint32_t k = TXT_N - txt_len;
        if (k > n) k = n;
        memcpy(txt + txt_len, s, k);
        txt_len += k;
        s += k;
        n -= k;
        if (txt_len == TXT_N) {
            FRESULT r = txt_flush();
            if (r != FR_OK) return r;
        }
    }
    return FR_OK;
}

/* ---------------- files ---------------- */

/* Highest session number already in GEOLOG, plus one. */
static uint32_t next_session(void)
{
    static DIR dir;
    static FILINFO fno;
    uint32_t best = 0;

    if (f_opendir(&dir, LOG_DIR) != FR_OK) return 1;
    for (;;) {
        if (f_readdir(&dir, &fno) != FR_OK || fno.fname[0] == 0) break;
        const char *n = fno.fname;
        if ((n[0] == 'S' || n[0] == 's') && n[5] == '_' &&
            n[1] >= '0' && n[1] <= '9' && n[2] >= '0' && n[2] <= '9' &&
            n[3] >= '0' && n[3] <= '9' && n[4] >= '0' && n[4] <= '9') {
            uint32_t v = (uint32_t)(n[1] - '0') * 1000u + (uint32_t)(n[2] - '0') * 100u +
                         (uint32_t)(n[3] - '0') * 10u + (uint32_t)(n[4] - '0');
            if (v > best) best = v;
        }
    }
    f_closedir(&dir);
    return best + 1u;
}

static int open_part(void)
{
    FRESULT r;
    char h[320];
    int n;

    for (;;) {
        if (part > 99u) {                     /* 8.3 names hold parts 00..99 */
            session++;
            part = 0;
            msg("# part 99 reached, carrying on as session %lu\r\n", (unsigned long)session);
        }
        snprintf(path, sizeof path, LOG_DIR "/S%04lu_%02lu.CSV",
                 (unsigned long)session, (unsigned long)part);
        r = f_open(&USERFile, path, FA_WRITE | FA_CREATE_NEW);
        if (r != FR_EXIST) break;
        part++;                               /* never overwrite an old file */
    }
    if (r != FR_OK) {
        msg("# cannot create %s (FatFs error %d)\r\n", path, (int)r);
        return 0;
    }
    file_open = 1;
    part_rows = 0;
    txt_len = 0;

    n = snprintf(h, sizeof h,
        "sample,code,microvolts\n"
        "# SM-24 geophone, ADS1256 %s, gain %lu, %lu samples/s, input buffer %s, VREF %lu mV\n"
        "# session %lu, part %lu (new part every %lu s). sample = count since logging started; a jump = lost samples\n"
        "# microvolts = code * 2*VREF/gain / 8388607. Ground velocity (m/s) = volts / " GEO_SENS_TEXT "\n",
        GEO_INPUTS_TEXT, (unsigned long)GEO_GAIN, (unsigned long)GEO_RATE_SPS,
        GEO_BUFFER_ON ? "on" : "off", (unsigned long)GEO_VREF_MV,
        (unsigned long)session, (unsigned long)part, (unsigned long)PART_SECONDS);
    if (n < 0 || n >= (int)sizeof h) n = 0;

    if (txt_put(h, (uint32_t)n) != FR_OK || txt_flush() != FR_OK || f_sync(&USERFile) != FR_OK) {
        msg("# cannot write to %s\r\n", path);
        f_close(&USERFile);
        file_open = 0;
        return 0;
    }
    msg("# logging to %s\r\n", path);
    return 1;
}

static FRESULT next_part(void)
{
    FRESULT r = txt_flush();
    if (r == FR_OK) r = f_close(&USERFile);
    file_open = 0;
    if (r != FR_OK) return r;
    part++;
    return open_part() ? FR_OK : FR_DISK_ERR;
}

static int start_card(void)
{
    FRESULT r;

    /* Start the card here, every time. CubeMX's diskio.c only calls the
     * driver's start-up once per reset, so f_mount() alone cannot restart it
     * (for example after the card was pulled out and put back). */
    if (SD_Init() & STA_NOINIT) {
        r = FR_NOT_READY;
    } else {
        r = f_mount(&USERFatFS, USERPath, 1);
    }
    if (r != FR_OK) {
        SD_InitInfo d = SD_LastInit();
        if (r == FR_NO_FILESYSTEM) {
            msg("# card answers, but it is not FAT32 (mount error 13) - reformat it\r\n");
        } else if (d.type != 0) {
            msg("# card started, but reading it failed (mount error %d) - check the wires - retrying\r\n",
                (int)r);
        } else if (d.cmd0 == 0xFF) {
            msg("# card not answering at all (CMD0=0xFF): check 3V3/GND, CS, SCK, MOSI, MISO - retrying\r\n");
        } else if (d.cmd0 == 0x00) {
            msg("# MISO stuck low (CMD0=0x00): check the MISO wire, Pmod pin 3 -> PB14 - retrying\r\n");
        } else if (d.cmd0 != 0x01) {
            msg("# garbled reply (CMD0=0x%02X): check SCK/MOSI wires and SPI2 mode (CPOL Low, CPHA 1 Edge) - retrying\r\n",
                d.cmd0);
        } else {
            msg("# card answered CMD0 but start-up failed (CMD8=0x%02X echo=0x%02X ACMD41=0x%02X, mount error %d) - retrying\r\n",
                d.cmd8, d.echo, d.acmd41, (int)r);
        }
        return 0;
    }
    r = f_mkdir(LOG_DIR);
    if (r != FR_OK && r != FR_EXIST) {
        msg("# cannot create folder %s (error %d)\r\n", LOG_DIR, (int)r);
        return 0;
    }
    if (session == 0) {
        session = next_session();
        part = 0;
        msg("# new session %lu\r\n", (unsigned long)session);
    }
    return open_part();
}

/* ---------------- main-loop work ---------------- */

/* Move samples from the ring buffer into the file. */
static FRESULT drain(void)
{
    char line[48];
    uint32_t h = r_head;
    __DMB();

    while (r_tail != h) {
        sample_t s = ring[r_tail & (RING_N - 1u)];
        __DMB();
        r_tail = r_tail + 1u;

        if (s.idx < idx_last_lo) idx_hi++;   /* sample counter passed 2^32 */
        idx_last_lo = s.idx;

        char *p = put_u64(line, ((uint64_t)idx_hi << 32) | s.idx);
        *p++ = ',';
        p = put_i32(p, s.code);
        *p++ = ',';
        p = put_uv(p, s.code);
        *p++ = '\n';
        FRESULT r = txt_put(line, (uint32_t)(p - line));
        if (r != FR_OK) return r;

#if UART_MIRROR
        char m[20] = ">adc:";
        char *q = put_i32(m + 5, s.code);
        *q++ = '\n';
        HAL_UART_Transmit(&LOG_UART, (uint8_t *)m, (uint16_t)(q - m), 5);
#endif
        if (++part_rows >= PART_ROWS) {
            r = next_part();
            if (r != FR_OK) return r;
        }
    }
    return FR_OK;
}

static void stop_logging(const char *why)
{
    g_armed = 0;
    if (file_open) {
        if (!card_full) {
            drain();
            txt_flush();
        }
        f_close(&USERFile);
        file_open = 0;
    }
    f_mount(0, USERPath, 0);
    msg("# %s: file closed, safe to power off. Press RESET for a new session.\r\n", why);
    state = ST_STOPPED;
}

static void card_error(FRESULT r)
{
    msg("# card error %d in %s - retrying, will continue in a new part\r\n", (int)r, path);
    if (file_open) {
        f_close(&USERFile);
        file_open = 0;
    }
    f_mount(0, USERPath, 0);
    SD_ForceReinit();
    part++;
    txt_len = 0;
    state = ST_WAIT_CARD;
    t_retry = HAL_GetTick();
}

/* 1 = card in the slot (or no card-detect pin set up), 0 = slot empty */
static int card_present(void)
{
#ifdef SD_CD_Pin
    return HAL_GPIO_ReadPin(SD_CD_GPIO_Port, SD_CD_Pin) == SD_CD_PRESENT_LEVEL;
#else
    return 1;
#endif
}

static int stop_button(void)
{
#ifdef B1_Pin
    if (HAL_GPIO_ReadPin(B1_GPIO_Port, B1_Pin) != GPIO_PIN_RESET) return 0;   /* B1 pulls low */
    HAL_Delay(30);                                                          /* debounce */
    return HAL_GPIO_ReadPin(B1_GPIO_Port, B1_Pin) == GPIO_PIN_RESET;
#else
    return 0;
#endif
}

static void led_update(uint32_t now)
{
#ifdef LOG_LED_Pin
    GPIO_PinState on;
    switch (state) {
    case ST_RUN:     on = ((now / 500u) & 1u) ? GPIO_PIN_SET : GPIO_PIN_RESET; break;
    case ST_STOPPED: on = GPIO_PIN_SET; break;
    default:         on = ((now / 100u) & 1u) ? GPIO_PIN_SET : GPIO_PIN_RESET; break;
    }
    HAL_GPIO_WritePin(LOG_LED_GPIO_Port, LOG_LED_Pin, on);
#else
    (void)now;
#endif
}

/* ---------------- public ---------------- */

void Logger_Init(SPI_HandleTypeDef *ads_spi)
{
    g_armed = 0;
    int r = ADS1256_Init(ads_spi, GEO_MUX, GEO_PGA, GEO_DRATE, GEO_BUFFER_ON);
    uint8_t st = ADS1256_ReadStatus();

    msg("\r\n# geophone SD logger. ADS1256 init=%d chip_id=%u (expect init=0, id=3)\r\n",
        r, (unsigned)(st >> 4));
    if (r != 0 || (st >> 4) != 3) {
        msg("# ADC not responding: check wiring and 5 V, then press RESET\r\n");
        state = ST_NO_ADC;
        return;
    }
#ifdef SD_CD_Pin
    msg("# card-detect pin reads %d -> %s\r\n",
        (int)HAL_GPIO_ReadPin(SD_CD_GPIO_Port, SD_CD_Pin),
        card_present() ? "card in" : "slot empty");
#endif
    state = ST_WAIT_CARD;
    t_retry = HAL_GetTick() - RETRY_MS;       /* try the card straight away */
}

void Logger_Task(void)
{
    uint32_t now = HAL_GetTick();
    FRESULT r;

    led_update(now);

    switch (state) {
    case ST_WAIT_CARD:
        if (now - t_retry < RETRY_MS) break;
        t_retry = now;
        if (!card_present()) {
            msg("# slot empty (card-detect). If a card IS in, flip SD_CD_PRESENT_LEVEL in geolog.c\r\n");
            break;
        }
        if (start_card()) {
            state = ST_RUN;
            t_sync = t_status = now;
            if (!g_armed) {                   /* first start: begin sampling */
                r_head = r_tail = 0;
                g_armed = 1;
            }
        }
        break;

    case ST_RUN:
        if (!card_present()) {                /* card pulled out: stop writing at once */
            msg("# card removed\r\n");
            card_error(FR_NOT_READY);
            break;
        }
        r = drain();
        if (r == FR_OK && now - t_sync >= SYNC_MS) {
            t_sync = now;
            r = txt_flush();
            if (r == FR_OK) r = f_sync(&USERFile);
        }
        if (r != FR_OK) {
            if (card_full) stop_logging("card full");
            else           card_error(r);
            break;
        }
        if (now - t_status >= STATUS_MS) {
            t_status = now;
            msg("# %s  rows=%lu  lost=%lu\r\n", path,
                (unsigned long)part_rows, (unsigned long)g_dropped);
        }
        if (stop_button()) {
            stop_logging("stop button");
        }
        break;

    case ST_NO_ADC:
    case ST_STOPPED:
    default:
        break;
    }
}
