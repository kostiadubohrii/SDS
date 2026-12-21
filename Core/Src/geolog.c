/*
 * geolog.c - log SM-24 geophones to CSV files on a microSD card
 * ADC: ADS1256 (24-bit, SPI) with one or two geophones, or ADS1115 (16-bit, I2C,
 * DFRobot DFR0553 board) with one. GEO_ADC and GEO_CHANNELS in geolog.h choose.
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
 *     ST-LINK serial port. With UART_MIRROR 1 every sample is sent too:
 *     ">adc:<code>" with one geophone, ">ab:<codeA>,<codeB>" with two.
 *     live_view.py (one) and live_view2.py (both) plot it in microvolts: they read
 *     the "# adc=... rate=... uv_per_code=... channels=..." line the logger sends.
 *   - With LIVE_WITHOUT_CARD 1 the samples stream to the laptop from power-on,
 *     card or no card. The file still starts at sample 0 when the card starts.
 *   - Optional LED: give any free GPIO_Output pin the user label LOG_LED.
 *     Slow blink = logging, fast blink = problem, steady = stopped, safe to unplug.
 *
 * CSV FORMAT, ONE GEOPHONE (one row per sample; 500 rows/s with the ADS1115, 1000 with the ADS1256)
 *     sample,code,microvolts
 *     # settings ...                    <- comment lines start with '#'
 *     0,-196,-1531.250
 *   sample     = sample number since logging started. A jump means samples were lost.
 *   code       = raw ADC value (16-bit ADS1115, 24-bit ADS1256)
 *   microvolts = geophone voltage
 *                ADS1115: code * 256000 / 32768       (7.8125 uV per code, +-256 mV)
 *                ADS1256: code * (2 * VREF / gain) / 8388607
 *   The header line says "... N samples/s"; steplib.py reads the rate from it.
 *
 * CSV FORMAT, TWO GEOPHONES (ADS1256; one row per pair, about 1030 rows/s)
 *     sample,codeA,codeB
 *     # ... 1034.523 samples/s per geophone ... b_delay_us=483.3
 *     # uv_per_code=0.009313226 ...
 *     0,-1234,5678
 *   codeA, codeB = raw ADC codes of geophone A (AIN0-AIN1) and B (AIN2-AIN3).
 *                  microvolts = code * uv_per_code; steplib.load_csv does that.
 *   The exact rate is measured at start-up and written in every header.
 *   B is converted half a sample period after A (b_delay_us), because the one
 *   ADC takes turns: A, B, A, B ...
 *   Codes only, no microvolt columns: half the bytes, so the card is written
 *   (and puts its small pulses on the input) no more often than with one geophone.
 *
 * HOW SAMPLES FLOW
 *   ADS1115: TIM3 interrupt every 2 ms -> I2C (interrupt-driven) reads the
 *            last conversion and starts the next -> ring buffer (8 s deep)
 *   ADS1256, one geophone: DRDY interrupt every 1 ms -> read over SPI -> ring buffer (4 s deep)
 *   ADS1256, two geophones: on each DRDY the interrupt points the ADC at the other
 *            geophone and restarts it (WREG MUX, SYNC, WAKEUP), then reads the
 *            conversion that just finished (datasheet "Cycling the ADS1256 Input
 *            Multiplexer"). One conversion = the ADC's settling time at DRATE 3750
 *            (about 0.44 ms, set by its crystal) + the SPI commands (about 0.04 ms
 *            at 1.3 MHz), so about 1030 A+B pairs per second -> ring buffer (4 s deep).
 *            At start-up the CPU clock is timed against the ADC crystal and the
 *            rate is measured with it, so the headers give the rate to about 0.01 %.
 *   main loop -> CSV text -> 8 KB blocks -> f_write
 *   The ring buffer rides out the pauses (up to a few hundred ms) while the
 *   card is busy, so no samples are lost while writing.
 *
 * CUBEMX CHANGES FOR THE ADS1115 (SPI2/SD, USART2 and FATFS stay as they are)
 *   1. Connectivity > I2C1: mode I2C. In the Pinout view click PB8 -> I2C1_SCL
 *      and PB9 -> I2C1_SDA (Arduino D15/D14; the default PB6/PB7 is the wrong pair).
 *      Parameter Settings: I2C Speed Mode = Fast Mode (400 kHz).
 *      NVIC Settings: tick "I2C1 event interrupt" and "I2C1 error interrupt".
 *   2. Timers > TIM3: Clock Source = Internal Clock. NVIC Settings: tick
 *      "TIM3 global interrupt". Leave prescaler/period: the code sets them.
 *   3. The ADS1256 SPI1 and DRDY settings can stay; they are not used.
 * CUBEMX CHANGES FOR THE ADS1256 (on top of SPI1/ADS1256 and SPI2/SD)
 *   1. ADS_DRDY pin: change GPIO_Input to GPIO_EXTIx (x = the pin number),
 *      GPIO mode "External Interrupt Mode with Falling edge trigger detection".
 *      NVIC tab: tick "EXTI line[...] interrupt".
 *   2. SPI1 Prescaler 64 (1.3125 MBits/s; the ADS1256 allows up to 1.92). Slower
 *      works too, but with two geophones it lowers the sample rate.
 *   3. Two geophones need nothing more in CubeMX. Wiring: geophone B + to AIN2,
 *      - to AIN3, its own 1 kOhm shunt, AIN3 biased at 1.65 V like AIN1.
 * BOTH
 *   - Project Manager > Linker Settings: Minimum Stack Size 0x1000.
 *   - FATFS: User-defined, USE_LFN = static buffer on the BSS (done), and
 *     paste user_diskio_snippet.c into user_diskio.c.
 *   - USART2 baud rate 921600 (as before).
 *   - Optional card detect: PB1 (Pmod pin 9) as GPIO_Input, Pull-up,
 *     user label SD_CD. Then the logger skips an empty slot and stops
 *     writing the moment the card is pulled out.
 *   Format the card as FAT32 (64 GB cards come as exFAT: use Rufus or guiformat).
 */
#include "geolog.h"
#include "fatfs.h"
#include "sd_spi.h"
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

/* ======================= settings ======================= */
#if GEO_ADC == GEO_ADC_ADS1115
#include "ads1115.h"
#define GEO_ADC_NAME     "ADS1115"
#define GEO_MUX          ADS1115_MUX_0_1  /* geophone on A0(+) / A1(-)            */
#define GEO_INPUTS_TEXT  "A0-A1"          /* for the file header                 */
#define GEO_PGA          ADS1115_PGA_256  /* +-256 mV full scale                 */
#define GEO_FSR_MV       256u             /* must match GEO_PGA                  */
#define GEO_DR           ADS1115_DR_860   /* each conversion ~1.2 ms             */
#define GEO_RATE_SPS     500u             /* timer rate. Lowered by itself if the  */
                                          /* I2C is too slow for it (start-up msg) */
#define GEO_TIM_CALLBACK 1                /* 1 = this file has HAL_TIM_PeriodElapsedCallback */
#define GEO_NV_NUM       ((int64_t)GEO_FSR_MV * 1000000)  /* full scale in nV */
#define GEO_NV_DEN       32768
#else
#include "ads1256.h"
#define GEO_ADC_NAME     "ADS1256"
#define GEO_PGA          ADS_PGA_64
#define GEO_GAIN         64u            /* must match GEO_PGA                    */
#define GEO_BUFFER_ON    1              /* 1 needs AIN1 (and AIN3) biased at about 1.65 V */
#define GEO_VREF_MV      2500u
#define GEO_NV_NUM       ((int64_t)(2ull * GEO_VREF_MV * 1000000ull / GEO_GAIN))  /* 78 125 000 nV */
#define GEO_NV_DEN       8388607
#if GEO_CHANNELS == 2
#define GEO_MUX_A        ADS_MUX(0, 1)  /* geophone A on AIN0(+) / AIN1(-)        */
#define GEO_MUX_B        ADS_MUX(2, 3)  /* geophone B on AIN2(+) / AIN3(-)        */
#define GEO_INPUTS_TEXT  "A = AIN0-AIN1 and B = AIN2-AIN3"
/* Rate of each conversion. Switching A/B gives about (datasheet Table 14, minus
 * our SPI time) 7500 -> 1450, 3750 -> 1030, 2000 -> 700, 1000 -> 410 samples/s
 * per geophone. Higher = noisier per reading. */
#define GEO_DRATE        ADS_DR_3750
#define GEO_DRATE_SPS    3750u          /* must match GEO_DRATE                  */
#define GEO_RATE_SPS     1000u          /* only a first guess: measured at start-up */
#define CAL_PERIODS      (GEO_DRATE_SPS / 4u)  /* time the CPU clock over 0.25 s  */
#define RATE_CONV        2048u          /* conversions to measure the rate over  */
#else
#define GEO_MUX          ADS_MUX(0, 1)  /* geophone on AIN0(+) / AIN1(-)          */
#define GEO_INPUTS_TEXT  "AIN0-AIN1"    /* for the file header                   */
#define GEO_DRATE        ADS_DR_1000
#define GEO_RATE_SPS     1000u          /* must match GEO_DRATE                  */
#endif
#define ADS_SPI_MAX_HZ   1920000u       /* SCLK limit: 7.68 MHz / 4              */
#endif
#define GEO_SENS_TEXT    "20.9"         /* SM-24 with 1 kOhm shunt, V/(m/s)      */
#define LIVE_WITHOUT_CARD 1             /* 1 = stream to the laptop even with no card */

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

#if (RING_N & (RING_N - 1u)) != 0
#error "RING_N must be a power of 2"
#endif

extern UART_HandleTypeDef LOG_UART;

typedef struct {
    uint32_t idx;      /* sample number (low 32 bits) */
    int32_t  code;     /* ADC code (geophone A with two) */
#if GEO_CHANNELS == 2
    int32_t  code_b;   /* geophone B */
#endif
} sample_t;

/* ---- shared with the interrupt ---- */
static sample_t          ring[RING_N];
static volatile uint32_t r_head;      /* written only by the interrupt */
static volatile uint32_t r_tail;      /* written only by the main loop */
static volatile uint32_t g_index;     /* samples taken */
static volatile uint32_t g_dropped;   /* samples lost (ring full, or missed by the ADC) */
static volatile uint8_t  g_armed;     /* 1 = samples go into the ring */

#if GEO_CHANNELS == 2
/* ---- two geophones: what the DRDY interrupt does ---- */
typedef enum { ADC_OFF, ADC_CALIB, ADC_SWITCH } adc_mode_t;
static volatile uint8_t  g_mode = ADC_OFF;
static volatile uint8_t  g_cur;       /* geophone being converted: 0 = A, 1 = B */
static volatile uint8_t  g_have_a;    /* 1 = g_code_a waits for its B */
static volatile int32_t  g_code_a;
static volatile int32_t  g_last_a, g_last_b;      /* latest pair, for the start-up check */
static volatile uint32_t g_conv;      /* conversions since the switching started */
static volatile uint32_t g_conv_cyc;  /* cycle counter at the latest DRDY */
static volatile uint32_t g_late;      /* conversions that took much longer than usual */
static volatile uint32_t g_late_cyc;  /* "much longer", in CPU cycles (0 = not known yet) */
static volatile uint32_t g_cal_n, g_cal_first, g_cal_last;
static uint32_t g_cpu_hz;             /* CPU clock, timed against the ADC crystal */
static uint32_t g_b_delay_ns;         /* B is converted this long after A */
static uint32_t st_conv, st_cyc;      /* g_conv and g_conv_cyc at the last status line */
#endif

/* ---- main loop only ---- */
typedef enum { ST_NO_ADC, ST_WAIT_CARD, ST_RUN, ST_STOPPED } state_t;

static state_t  state = ST_NO_ADC;
static uint32_t g_rate = GEO_RATE_SPS;  /* samples/s actually used (per geophone) */
static uint32_t g_rate_mhz = GEO_RATE_SPS * 1000u;  /* the same in 1/1000 samples/s */
static int      logging_started;      /* 1 once the first file has been opened */
#if GEO_ADC == GEO_ADC_ADS1115
static TIM_HandleTypeDef *g_tim;
#endif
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
    int64_t nv = ((int64_t)code * GEO_NV_NUM) / GEO_NV_DEN;
    if (nv < 0) { *p++ = '-'; nv = -nv; }
    p = put_u32(p, (uint32_t)(nv / 1000));
    uint32_t f = (uint32_t)(nv % 1000);
    *p++ = '.';
    *p++ = (char)('0' + f / 100u);
    *p++ = (char)('0' + (f / 10u) % 10u);
    *p++ = (char)('0' + f % 10u);
    return p;
}

/* microvolts per code as text with 9 decimals, e.g. "0.009313226" */
static void uvpc_text(char *b, size_t n)
{
    uint64_t fv = (uint64_t)GEO_NV_NUM * 1000000u / (uint64_t)GEO_NV_DEN;   /* femtovolts per code */
    snprintf(b, n, "%lu.%09lu", (unsigned long)(fv / 1000000000u), (unsigned long)(fv % 1000000000u));
}

/* "# adc=ADS1256 rate=1034.523 uv_per_code=0.009313226 channels=2"
 * live_view.py and live_view2.py read this line. rate = samples/s per geophone. */
static void adc_line(void)
{
    char u[24];
    uvpc_text(u, sizeof u);
    msg("# adc=%s rate=%lu.%03lu uv_per_code=%s channels=%u\r\n", GEO_ADC_NAME,
        (unsigned long)(g_rate_mhz / 1000u), (unsigned long)(g_rate_mhz % 1000u), u,
        (unsigned)GEO_CHANNELS);
}

/* ---------------- interrupt: one sample per period ---------------- */

/* One sample (one A/B pair with two geophones) into the ring. Interrupt context. */
static void ring_push(int32_t code, int32_t code_b, uint32_t skipped)
{
    if (!g_armed) return;
    if (skipped) {                           /* the ADC missed some: keep the count right */
        g_index += skipped;
        g_dropped += skipped;
    }
    uint32_t h = r_head;
    if (h - r_tail < RING_N) {
        sample_t *s = &ring[h & (RING_N - 1u)];
        s->idx  = g_index;
        s->code = code;
#if GEO_CHANNELS == 2
        s->code_b = code_b;
#else
        (void)code_b;
#endif
        __DMB();                             /* sample stored before head moves */
        r_head = h + 1u;
    } else {
        g_dropped++;
    }
    g_index++;
}

void Logger_OnSample(int32_t code, uint32_t skipped)
{
    ring_push(code, 0, skipped);
}

#if GEO_ADC == GEO_ADC_ADS1115

void Logger_OnTimer(TIM_HandleTypeDef *htim)
{
    if (g_tim && htim->Instance == g_tim->Instance) {
        ADS1115_OnTick();
    }
}

#if GEO_TIM_CALLBACK
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    Logger_OnTimer(htim);
}
#endif

#else

#if GEO_CHANNELS == 2

/* DRDY: the conversion of geophone g_cur is done. Start the other one, read this one. */
void Logger_OnDrdy(void)
{
    uint32_t now = DWT->CYCCNT;
    uint8_t mode = g_mode;

    if (mode == ADC_SWITCH) {
        uint8_t ch = g_cur;
        int32_t code = ADS1256_SwitchRead(ch ? GEO_MUX_A : GEO_MUX_B);
        g_cur = (uint8_t)(ch ^ 1u);
        if (g_late_cyc != 0u && now - g_conv_cyc > g_late_cyc) {
            g_late++;                            /* this interrupt came late: timing glitch */
        }
        g_conv_cyc = now;
        g_conv++;
        if (ch == 0u) {
            g_code_a = code;
            g_have_a = 1;
        } else if (g_have_a) {                   /* B completes the pair */
            int32_t a = g_code_a;
            g_have_a = 0;
            g_last_a = a;
            g_last_b = code;
            ring_push(a, code, 0);
        }
    } else if (mode == ADC_CALIB) {              /* start-up: time the DRDYs */
        (void)ADS1256_ReadSample();
        if (g_cal_n == 0u) g_cal_first = now;
        g_cal_last = now;
        g_cal_n++;
    }
    /* ADC_OFF: the main loop is still setting the ADC up, leave the SPI alone */
}

#else

void Logger_OnDrdy(void)
{
    if (!g_armed) return;
    Logger_OnSample(ADS1256_ReadSample(), 0);   /* DRDY is already low: reads at once */
}

#endif

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    if (GPIO_Pin == ADS_DRDY_Pin) {
        Logger_OnDrdy();
    }
}

#endif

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
    char h[768];                              /* the two-geophone header is ~490 bytes */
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

#if GEO_ADC == GEO_ADC_ADS1115
    n = snprintf(h, sizeof h,
        "sample,code,microvolts\n"
        "# SM-24 geophone, ADS1115 %s, +-%lu mV, %lu samples/s (one single-shot conversion per sample, 860 SPS setting), I2C 0x%02X\n"
        "# session %lu, part %lu (new part every %lu s). sample = count since logging started; a jump = lost samples\n"
        "# microvolts = code * %lu000 / 32768. Ground velocity (m/s) = volts / " GEO_SENS_TEXT "\n",
        GEO_INPUTS_TEXT, (unsigned long)GEO_FSR_MV, (unsigned long)g_rate,
        (unsigned)ADS1115_GetInfo()->addr,
        (unsigned long)session, (unsigned long)part, (unsigned long)PART_SECONDS,
        (unsigned long)GEO_FSR_MV);
#elif GEO_CHANNELS == 2
    {
        char u[24];
        uvpc_text(u, sizeof u);
        n = snprintf(h, sizeof h,
            "sample,codeA,codeB\n"
            "# 2 x SM-24 geophone, ADS1256 switching between %s: gain %lu, DRATE %lu, input buffer %s, VREF %lu mV\n"
            "# %lu.%03lu samples/s per geophone (measured against the ADC crystal). B is read half a sample after A: b_delay_us=%lu.%lu\n"
            "# session %lu, part %lu (new part every %lu s). sample = count since logging started; a jump = lost samples\n"
            "# uv_per_code=%s (microvolts = code * 2*VREF/gain / 8388607). Ground velocity (m/s) = volts / " GEO_SENS_TEXT "\n",
            GEO_INPUTS_TEXT, (unsigned long)GEO_GAIN, (unsigned long)GEO_DRATE_SPS,
            GEO_BUFFER_ON ? "on" : "off", (unsigned long)GEO_VREF_MV,
            (unsigned long)(g_rate_mhz / 1000u), (unsigned long)(g_rate_mhz % 1000u),
            (unsigned long)(g_b_delay_ns / 1000u), (unsigned long)((g_b_delay_ns % 1000u) / 100u),
            (unsigned long)session, (unsigned long)part, (unsigned long)PART_SECONDS, u);
    }
#else
    n = snprintf(h, sizeof h,
        "sample,code,microvolts\n"
        "# SM-24 geophone, ADS1256 %s, gain %lu, %lu samples/s, input buffer %s, VREF %lu mV\n"
        "# session %lu, part %lu (new part every %lu s). sample = count since logging started; a jump = lost samples\n"
        "# microvolts = code * 2*VREF/gain / 8388607. Ground velocity (m/s) = volts / " GEO_SENS_TEXT "\n",
        GEO_INPUTS_TEXT, (unsigned long)GEO_GAIN, (unsigned long)g_rate,
        GEO_BUFFER_ON ? "on" : "off", (unsigned long)GEO_VREF_MV,
        (unsigned long)session, (unsigned long)part, (unsigned long)PART_SECONDS);
#endif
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

/* one sample to the laptop as ">adc:<code>", or ">ab:<codeA>,<codeB>" with two geophones */
static void mirror(const sample_t *s)
{
#if UART_MIRROR
#if GEO_CHANNELS == 2
    char m[32] = ">ab:";
    char *q = put_i32(m + 4, s->code);
    *q++ = ',';
    q = put_i32(q, s->code_b);
#else
    char m[20] = ">adc:";
    char *q = put_i32(m + 5, s->code);
#endif
    *q++ = '\n';
    HAL_UART_Transmit(&LOG_UART, (uint8_t *)m, (uint16_t)(q - m), 5);
#else
    (void)s;
#endif
}

/* Before the first file: samples only go to the laptop. */
static void live_drain(void)
{
    uint32_t h = r_head;
    __DMB();
    while (r_tail != h) {
        sample_t s = ring[r_tail & (RING_N - 1u)];
        __DMB();
        r_tail = r_tail + 1u;
        mirror(&s);
    }
}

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
#if GEO_CHANNELS == 2
        p = put_i32(p, s.code_b);
#else
        p = put_uv(p, s.code);
#endif
        *p++ = '\n';
        FRESULT r = txt_put(line, (uint32_t)(p - line));
        if (r != FR_OK) return r;

        mirror(&s);
        if (++part_rows >= (uint32_t)PART_SECONDS * g_rate) {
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

/* ---------------- start-up ---------------- */

/* The ADC works: wait for the card (and stream to the laptop meanwhile). */
static void adc_ready(void)
{
#ifdef SD_CD_Pin
    msg("# card-detect pin reads %d -> %s\r\n",
        (int)HAL_GPIO_ReadPin(SD_CD_GPIO_Port, SD_CD_Pin),
        card_present() ? "card in" : "slot empty");
#endif
    state = ST_WAIT_CARD;
    t_retry = HAL_GetTick() - RETRY_MS;       /* try the card straight away */
    t_status = HAL_GetTick();
#if LIVE_WITHOUT_CARD
    r_head = r_tail = 0;
    g_armed = 1;
#endif
}

#if GEO_ADC == GEO_ADC_ADS1115

/* The timer's input clock: PCLK, or 2 x PCLK when the APB divider is not 1. */
static uint32_t tim_clock_hz(TIM_HandleTypeDef *htim)
{
    int apb2 = (htim->Instance == TIM1)
#ifdef TIM8
            || (htim->Instance == TIM8)
#endif
#ifdef TIM9
            || (htim->Instance == TIM9)
#endif
#ifdef TIM10
            || (htim->Instance == TIM10)
#endif
#ifdef TIM11
            || (htim->Instance == TIM11)
#endif
            ;
    uint32_t pclk = apb2 ? HAL_RCC_GetPCLK2Freq() : HAL_RCC_GetPCLK1Freq();
    uint32_t ppre = apb2 ? ((RCC->CFGR & RCC_CFGR_PPRE2) >> RCC_CFGR_PPRE2_Pos)
                         : ((RCC->CFGR & RCC_CFGR_PPRE1) >> RCC_CFGR_PPRE1_Pos);
    uint32_t div = (ppre < 4u) ? 1u : (2u << (ppre - 4u));   /* 0xx = 1, 100 = 2, 101 = 4 ... */
#ifdef RCC_DCKCFGR_TIMPRE
    if (RCC->DCKCFGR & RCC_DCKCFGR_TIMPRE) {
        return (div <= 4u) ? HAL_RCC_GetHCLKFreq() : 4u * pclk;
    }
#endif
    return (div == 1u) ? pclk : 2u * pclk;
}

/* Interrupt 'rate' times a second (counter at 1 MHz). */
static int tick_start(TIM_HandleTypeDef *htim, uint32_t rate)
{
    uint32_t psc = tim_clock_hz(htim) / 1000000u - 1u;
    uint32_t arr = 1000000u / rate - 1u;

    HAL_TIM_Base_Stop_IT(htim);
    __HAL_TIM_SET_PRESCALER(htim, psc);
    __HAL_TIM_SET_AUTORELOAD(htim, arr);
    __HAL_TIM_SET_COUNTER(htim, 0);
    htim->Init.Prescaler = psc;
    htim->Instance->EGR = TIM_EGR_UG;           /* load the new prescaler now */
    __HAL_TIM_CLEAR_FLAG(htim, TIM_FLAG_UPDATE);
    return HAL_TIM_Base_Start_IT(htim) == HAL_OK;
}

/* GEO_RATE_SPS if the I2C and the conversion fit in one period, else the next lower rate that fits */
static uint32_t pick_rate(const ADS1115_Info *in)
{
    static const uint16_t rates[] = { 500, 400, 250, 200, 125, 100 };
    uint32_t need_us = in->xfer_us + in->conv_us + 150u;    /* + margin for other interrupts */

    if (1000000u / GEO_RATE_SPS >= need_us) return GEO_RATE_SPS;
    for (unsigned i = 0; i < sizeof rates / sizeof rates[0]; i++) {
        if (rates[i] < GEO_RATE_SPS && 1000000u / rates[i] >= need_us) return rates[i];
    }
    return 100u;
}

void Logger_Init(I2C_HandleTypeDef *ads_i2c, TIM_HandleTypeDef *tick_tim)
{
    g_armed = 0;
    g_tim = tick_tim;
    int r = ADS1115_Init(ads_i2c, GEO_MUX, GEO_PGA, GEO_DR);
    const ADS1115_Info *in = ADS1115_GetInfo();

    msg("\r\n# geophone SD logger, ADC = ADS1115 (16-bit, I2C)\r\n");
    if (!in->pins_ok) {
        msg("# PB8/PB9 are not set to I2C: in CubeMX click PB8 -> I2C1_SCL and PB9 -> I2C1_SDA\r\n");
    } else {
        msg("# I2C lines at start-up: SCL=%u SDA=%u (both should be 1)%s\r\n",
            (unsigned)in->scl, (unsigned)in->sda,
            in->freed ? ". SDA was stuck low: clocked it free" : "");
    }
    if (ads_i2c->Init.ClockSpeed < 400000u) {
        msg("# I2C1 runs at %lu Hz: set I2C Speed Mode = Fast Mode (400 kHz) in CubeMX\r\n",
            (unsigned long)ads_i2c->Init.ClockSpeed);
    }
    if (r == ADS1115_NO_ANSWER) {
        msg("# no ADS1115 answered at 0x48-0x4B. Check: + to 3V3, - to GND, C to PB8 (D15), D to PB9 (D14), then press RESET\r\n");
        state = ST_NO_ADC;
        return;
    }
    if (r == ADS1115_BAD_CONFIG) {
        msg("# a chip answered at 0x%02X but its config reads 0x%04X, not 0x%04X: is it an ADS1115?\r\n",
            (unsigned)in->addr, (unsigned)in->config, (unsigned)in->expect);
        state = ST_NO_ADC;
        return;
    }
    if (r != ADS1115_OK) {
        msg("# I2C error talking to the chip at 0x%02X: check the wires, then press RESET\r\n",
            (unsigned)in->addr);
        state = ST_NO_ADC;
        return;
    }

    g_rate = pick_rate(in);
    g_rate_mhz = g_rate * 1000u;
    msg("# ADS1115 at 0x%02X, config 0x%04X (expect 0x%04X). One conversion %lu us, I2C %lu us per sample\r\n",
        (unsigned)in->addr, (unsigned)in->config, (unsigned)in->expect,
        (unsigned long)in->conv_us, (unsigned long)in->xfer_us);
    if (g_rate != GEO_RATE_SPS) {
        msg("# that does not fit %lu samples/s: using %lu\r\n",
            (unsigned long)GEO_RATE_SPS, (unsigned long)g_rate);
    }

    ADS1115_Start(Logger_OnSample);
    if (!tick_start(tick_tim, g_rate)) {
        msg("# the sample timer did not start: check TIM3 in CubeMX (Clock Source = Internal Clock)\r\n");
        state = ST_NO_ADC;
        return;
    }
    HAL_Delay(50);                            /* about 25 samples' worth: check they come */
    if (ADS1115_Ticks() == 0u) {
        msg("# the timer interrupt is not firing: tick \"TIM3 global interrupt\" (TIM3 > NVIC Settings) in CubeMX\r\n");
        state = ST_NO_ADC;
        return;
    }
    if (ADS1115_Samples() == 0u) {
        msg("# no samples arrive: tick \"I2C1 event interrupt\" and \"I2C1 error interrupt\" (I2C1 > NVIC Settings) in CubeMX\r\n");
        state = ST_NO_ADC;
        return;
    }
    msg("# sampling %s at %lu samples/s, +-%lu mV, 7.8125 uV per code (clips at about 12 mm/s)\r\n",
        GEO_INPUTS_TEXT, (unsigned long)g_rate, (unsigned long)GEO_FSR_MV);
    adc_line();
    adc_ready();
}

#else

/* SPI clock of the ADS1256's SPI port, from its prescaler */
static uint32_t spi_hz(SPI_HandleTypeDef *h)
{
    int apb2 = (h->Instance == SPI1)
#ifdef SPI4
            || (h->Instance == SPI4)
#endif
#ifdef SPI5
            || (h->Instance == SPI5)
#endif
            ;
    uint32_t pclk = apb2 ? HAL_RCC_GetPCLK2Freq() : HAL_RCC_GetPCLK1Freq();
    return pclk / (2u << ((h->Init.BaudRatePrescaler >> SPI_CR1_BR_Pos) & 7u));
}

#if GEO_CHANNELS == 2

static void dwt_on(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

/* g_conv and g_conv_cyc, read together */
static void conv_snapshot(uint32_t *n, uint32_t *cyc)
{
    __disable_irq();
    *n = g_conv;
    *cyc = g_conv_cyc;
    __enable_irq();
}

/* 1 once g_conv reaches n, 0 if ms ran out first */
static int wait_conv(uint32_t n, uint32_t ms)
{
    uint32_t t0 = HAL_GetTick();
    while ((int32_t)(g_conv - n) < 0) {
        if (HAL_GetTick() - t0 > ms) return 0;
    }
    return 1;
}

/* samples/s per geophone, in 1/1000, from dn conversions in dcyc CPU cycles */
static uint32_t pair_rate_mhz(uint32_t dn, uint32_t dcyc)
{
    if (dcyc == 0u) return 0u;
    return (uint32_t)(((uint64_t)g_cpu_hz * 1000u * dn) / (2ull * dcyc));
}

/* "-1234 (-11.493 uV)" */
static void code_text(char *b, int32_t code)
{
    char *p = put_i32(b, code);
    p = strcpy(p, " (") + 2;
    p = put_uv(p, code);
    strcpy(p, " uV)");
}

static void check_reading(const char *name, int32_t code)
{
    if (code > 8300000 || code < -8300000) {
        msg("# geophone %s reads full scale: is it connected, with its 1 kOhm shunt, and its - input biased at 1.65 V?\r\n",
            name);
    }
}

/* Start-up for two geophones. The ADC is converting A non-stop.
 * 1. Time the CPU clock against the ADC crystal (DRDY every 1/GEO_DRATE_SPS s).
 * 2. Start switching between A and B on every DRDY.
 * 3. Measure the conversions per second with that clock.
 * Returns 1 when the switching runs. */
static int start_switching(void)
{
    dwt_on();

    __disable_irq();
    g_cal_n = 0;
    g_mode = ADC_CALIB;
    __enable_irq();
    uint32_t t0 = HAL_GetTick();
    while (g_cal_n < CAL_PERIODS + 1u && HAL_GetTick() - t0 < 1000u) {
    }

    /* straight on to switching, so no conversion goes unread in between */
    __disable_irq();
    uint32_t edges = g_cal_n, first = g_cal_first, last = g_cal_last;
    if (edges >= CAL_PERIODS + 1u) {
        g_cur = 0;                          /* the ADC is converting A */
        g_have_a = 0;
        g_conv = 0;
        g_late = 0;
        g_late_cyc = 0;
        g_mode = ADC_SWITCH;
    } else {
        g_mode = ADC_OFF;
    }
    __enable_irq();

    if (edges < CAL_PERIODS + 1u) {
        msg("# only %lu DRDY interrupts in 1 s (expect %lu): ADS_DRDY must be GPIO_EXTI, falling edge, with its EXTI line ticked in NVIC\r\n",
            (unsigned long)edges, (unsigned long)GEO_DRATE_SPS);
        return 0;
    }
    uint32_t periods = edges - 1u;
    uint64_t hz = ((uint64_t)(last - first) * GEO_DRATE_SPS + periods / 2u) / periods;
    if (hz < SystemCoreClock / 10u * 9u || hz > SystemCoreClock / 10u * 11u) {
        msg("# CPU clock timed against the ADC crystal: %lu Hz, too far from %lu (noisy DRDY wire?). Using %lu\r\n",
            (unsigned long)hz, (unsigned long)SystemCoreClock, (unsigned long)SystemCoreClock);
        g_cpu_hz = SystemCoreClock;
    } else {
        g_cpu_hz = (uint32_t)hz;
        msg("# CPU clock %lu Hz, timed against the ADC crystal (nominal %lu)\r\n",
            (unsigned long)g_cpu_hz, (unsigned long)SystemCoreClock);
    }

    uint32_t n0, c0, n1, c1;
    if (!wait_conv(64u, 200u)) {
        msg("# the ADC stopped when switching to geophone B (%lu conversions): check SPI1 and DRDY, then press RESET\r\n",
            (unsigned long)g_conv);
        g_mode = ADC_OFF;
        return 0;
    }
    conv_snapshot(&n0, &c0);
    if (!wait_conv(n0 + RATE_CONV, 3000u)) {
        msg("# switching between A and B stalled after %lu conversions: press RESET\r\n",
            (unsigned long)g_conv);
        g_mode = ADC_OFF;
        return 0;
    }
    conv_snapshot(&n1, &c1);

    uint32_t period = (c1 - c0) / (n1 - n0);         /* CPU cycles per conversion */
    uint32_t mhz = pair_rate_mhz(n1 - n0, c1 - c0);
    if (mhz < 100000u || mhz > 5000000u) {
        msg("# measured %lu.%03lu samples/s per geophone does not look right: the headers will say %lu\r\n",
            (unsigned long)(mhz / 1000u), (unsigned long)(mhz % 1000u), (unsigned long)GEO_RATE_SPS);
        mhz = GEO_RATE_SPS * 1000u;
        period = SystemCoreClock / (2u * GEO_RATE_SPS);
    }
    g_late_cyc = period + period / 2u;
    g_rate_mhz = mhz;
    g_rate = (mhz + 500u) / 1000u;
    g_b_delay_ns = (uint32_t)(((uint64_t)period * 1000000000ull) / g_cpu_hz);
    st_conv = n1;
    st_cyc = c1;

    msg("# switching A/B: %lu.%03lu samples/s per geophone; B is read %lu.%lu us after A\r\n",
        (unsigned long)(mhz / 1000u), (unsigned long)(mhz % 1000u),
        (unsigned long)(g_b_delay_ns / 1000u), (unsigned long)((g_b_delay_ns % 1000u) / 100u));

    char ta[40], tb[40];
    int32_t a = g_last_a, b = g_last_b;
    code_text(ta, a);
    code_text(tb, b);
    msg("# latest reading: A %s, B %s\r\n", ta, tb);
    check_reading("A", a);
    check_reading("B", b);
    return 1;
}

/* the rate since the last call, for the status line; 0 = no conversions at all */
static uint32_t status_rate(void)
{
    uint32_t n, c;
    conv_snapshot(&n, &c);
    uint32_t r = (n != st_conv) ? pair_rate_mhz(n - st_conv, c - st_cyc) : 0u;
    st_conv = n;
    st_cyc = c;
    return r;
}

#endif

void Logger_Init(SPI_HandleTypeDef *ads_spi)
{
    g_armed = 0;
#if GEO_CHANNELS == 2
    g_mode = ADC_OFF;
    int r = ADS1256_Init(ads_spi, GEO_MUX_A, GEO_PGA, GEO_DRATE, GEO_BUFFER_ON);
#else
    int r = ADS1256_Init(ads_spi, GEO_MUX, GEO_PGA, GEO_DRATE, GEO_BUFFER_ON);
#endif
    uint8_t st = ADS1256_ReadStatus();
    uint32_t sclk = spi_hz(ads_spi);

    msg("\r\n# geophone SD logger, %u geophone%s. ADS1256 init=%d chip_id=%u (expect init=0, id=3)\r\n",
        (unsigned)GEO_CHANNELS, GEO_CHANNELS == 2 ? "s" : "", r, (unsigned)(st >> 4));
    if (sclk > ADS_SPI_MAX_HZ) {
        msg("# SPI to the ADS1256 runs at %lu kHz, above its %lu kHz limit: set the SPI1 prescaler to 64 in CubeMX\r\n",
            (unsigned long)(sclk / 1000u), (unsigned long)(ADS_SPI_MAX_HZ / 1000u));
    }
#if GEO_CHANNELS == 2
    else if (sclk < 1000000u) {
        msg("# SPI to the ADS1256 runs at %lu kHz: the SPI1 prescaler 64 (1312 kHz) gives a higher sample rate\r\n",
            (unsigned long)(sclk / 1000u));
    }
#endif
    if (r != 0 || (st >> 4) != 3) {
        msg("# ADC not responding: check wiring and 5 V, then press RESET\r\n");
        state = ST_NO_ADC;
        return;
    }
#if GEO_CHANNELS == 2
    if (!start_switching()) {
        state = ST_NO_ADC;
        return;
    }
#endif
    adc_line();
    adc_ready();
}

#endif

/* ---------------- main loop ---------------- */

void Logger_Task(void)
{
    uint32_t now = HAL_GetTick();
    FRESULT r;

    led_update(now);
#if GEO_ADC == GEO_ADC_ADS1115
    if (state != ST_NO_ADC) ADS1115_Service();  /* restarts a stuck I2C bus */
#endif

    switch (state) {
    case ST_WAIT_CARD:
        if (!logging_started) {
#if LIVE_WITHOUT_CARD
            live_drain();                     /* to the laptop only */
#endif
            if (now - t_status >= STATUS_MS) {
                t_status = now;
#if GEO_CHANNELS == 2
                if (status_rate() == 0u) {
                    msg("# the ADC stopped converting: check its 5 V supply and the DRDY wire, then press RESET\r\n");
                }
#endif
                adc_line();
            }
        }
        if (now - t_retry < RETRY_MS) break;
        t_retry = now;
        if (!card_present()) {
            msg("# slot empty (card-detect). If a card IS in, flip SD_CD_PRESENT_LEVEL in geolog.c\r\n");
            break;
        }
        if (start_card()) {
            state = ST_RUN;
            t_sync = t_status = now;
#if GEO_CHANNELS == 2
            (void)status_rate();              /* the status rate counts from here */
#endif
            if (!logging_started) {           /* first file: count from sample 0 */
                logging_started = 1;
                __disable_irq();
                r_tail = r_head;              /* drop what was only streamed */
                g_index = 0;
                g_dropped = 0;
#if GEO_CHANNELS == 2
                g_have_a = 0;                 /* row 0 = a fresh A/B pair */
#endif
                g_armed = 1;
                __enable_irq();
                idx_hi = 0;
                idx_last_lo = 0;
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
#if GEO_ADC == GEO_ADC_ADS1115
            msg("# %s  rows=%lu  lost=%lu  i2c_errors=%lu\r\n", path,
                (unsigned long)part_rows, (unsigned long)g_dropped,
                (unsigned long)ADS1115_Errors());
#elif GEO_CHANNELS == 2
            {
                uint32_t rr = status_rate();
                msg("# %s  rows=%lu  lost=%lu  rate=%lu.%02lu  late=%lu\r\n", path,
                    (unsigned long)part_rows, (unsigned long)g_dropped,
                    (unsigned long)(rr / 1000u), (unsigned long)((rr % 1000u) / 10u),
                    (unsigned long)g_late);
                if (rr == 0u) {
                    msg("# the ADC stopped converting: check its 5 V supply and the DRDY wire, then press RESET\r\n");
                }
            }
#else
            msg("# %s  rows=%lu  lost=%lu\r\n", path,
                (unsigned long)part_rows, (unsigned long)g_dropped);
#endif
            adc_line();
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
