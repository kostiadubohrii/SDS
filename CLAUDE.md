# SM-24 seismic footstep logger: project context for Claude Code

Final-year project (Cardiff University EN3400; student Kostiantyn Dubohrii, supervisor
Dr Alistair Reid). Goal: detect people walking from ground vibration with an SM-24 geophone,
a 24-bit ADS1256 ADC and an STM32 Nucleo, logging to microSD to build a footstep dataset;
later on-device detection and LoRa alerts. This file summarises decisions made in a long
design chat with Claude. Keep it up to date when something changes.

The user prefers short, direct answers.

## Hardware (as wired now)

- Board: NUCLEO-F411RE until the replacement NUCLEO-F401RE arrives. Same Nucleo-64 pinout;
  F401RE = 84 MHz, 512 KB flash, 96 KB RAM. The firmware needs about 48 KB RAM and already
  runs the core at 84 MHz, so it runs unchanged once the CubeMX project is migrated with the
  same pins and peripheral names.
- Clocks: HCLK 84 MHz from the internal HSI (about 1.1 % fast; sample timing comes from the
  ADS1256's own 7.68 MHz crystal, not the MCU). APB1 42 MHz (SPI2), APB2 84 MHz (SPI1).
- Geophone: SM-24, G = 28.8 V/(m/s), coil 375 ohm, 1 kohm shunt across it: damping 0.69,
  sensitivity 20.9 V/(m/s) = 20.9 uV per um/s. Geophone + to AIN0, - to AIN1.
- Bias: 10 kohm from 3V3 to AIN1 and 10 kohm from AIN1 to GND (AIN1 = 1.65 V). Needed because
  the ADS1256 input buffer only works for inputs between AGND and AVDD - 2 V.
- ADS1256 module (5 V supply): SPI1, mode 1 (CPOL low, CPHA 2nd edge). SCLK must be
  <= 1.92 MHz: prescaler 64 on 84 MHz = 1.3125 MHz (check CubeMX).
  PA5 SCK, PA6 MISO, PA7 MOSI, PB6 = ADS_CS (output, idle high), PA9 = ADS_DRDY (EXTI,
  falling edge). Settings: AIN0-AIN1, gain 64, 1000 samples/s, input buffer on, VREF 2.5 V.
  uV = code * 2*VREF/gain / 8388607 (9.313 nV per code; full scale +-78.125 mV = +-3.7 mm/s).
- microSD: Digilent Pmod MicroSD (12-pin) on SPI2, mode 0: PB13 SCK, PB14 MISO (pull-up),
  PB15 MOSI, PB12 = SD_CS, PB1 = SD_CD (optional, pull-up). Prescaler 128 (328 kHz) while the
  card starts, then 8 (5.25 MHz).
- Fallback ADC: ADS1115 on a DFRobot DFR0553, I2C1 PB8 SCL / PB9 SDA at 400 kHz, TIM3 paces
  it at 500 samples/s. Its rounding noise is above the quiet outdoor background: close-range
  tests only.
- USART2 (PA2/PA3, ST-LINK virtual COM port) at 921600 baud: '#' status lines and an optional
  '>adc:' sample mirror for live_view.py.
- Blue button B1 (PC13) = safe stop. Black RESET = new session.
- Power: 9 V battery pack -> fuse -> Schottky diode -> switch -> VIN. JP5 on E5V (pins 2-3)
  and JP1 off when on battery; connect the battery before USB. Never put more than 5.25 V on
  E5V (that killed the first board).

## Firmware (Core/Src, Core/Inc)

- geolog.c / geolog.h: the logger. GEO_ADC in geolog.h selects GEO_ADC_ADS1256 (current
  setup) or GEO_ADC_ADS1115. main.c calls Logger_Init(&hspi1) (ADS1256) or
  Logger_Init(&hi2c1, &htim3) (ADS1115) in USER CODE 2, and Logger_Task() in the while loop.
  geolog.c provides HAL_GPIO_EXTI_Callback (and HAL_TIM_PeriodElapsedCallback for the ADS1115).
  - DRDY interrupt -> read one sample over SPI1 -> ring buffer RING_N = 4096 entries of
    sample_t {uint32 idx; int32 code} (about 4 s at 1000 samples/s).
  - Main loop -> CSV text -> TXT_N = 8192-byte blocks -> f_write. f_sync every SYNC_MS = 2000.
    New file part every PART_SECONDS = 3600. Card retry every RETRY_MS = 1000.
  - Files GEOLOG/Sxxxx_yy.CSV (session, part). Header lines start with '#'.
    Data rows: sample,code,microvolts. A jump in 'sample' means lost samples.
  - Options: UART_MIRROR, LIVE_WITHOUT_CARD, optional LOG_LED GPIO label.
- ads1256.c / ads1256.h: ADS1256_Init(hspi, mux, pga, drate, buffer), ADS1256_SetMux(),
  ADS_MUX(p, n).
- ads1115.c / ads1115.h: interrupt-driven I2C single-shot driver.
- sd_spi.c / sd_spi.h plus user_diskio_snippet.c: FatFs user-defined driver on SPI2.
  sdtest.c / sdtest.h: stand-alone card test.
- CubeMX: Minimum Stack Size 0x1000; FATFS user-defined, USE_LFN static buffer on the BSS.

## Python tools (footstep/ folder)

- Copied into this repo from D:\SDS_python\code (Dec 2026); the STM32 build ignores the
  folder. Setup: pip install -r footstep/requirements.txt. Recordings, labels, denoised files,
  pictures and models are git-ignored: keep them in footstep/data/ or outside the repo.
- Not in the repo yet: label_steps.py, make_dataset.py, train_model.py, detect.py (they were
  not found on this PC).
- steplib.py: settings at the top (FS 1000, band 10-100 Hz, 50 Hz notch Q30, 8 Hz envelope,
  10 s running-median background, trigger at 2x background, candidates >= 0.25 s apart,
  0.5 s feature window, 18 FEATURES, walking_events = >= 3 steps 0.3-1.2 s apart).
- label_steps.py -> make_dataset.py -> train_model.py (random forest + SVM, folds grouped by
  recording) -> detect.py. Also wavelet_denoise.py and live_view.py (serial live plot;
  --adc ADS1256, --demo, --save). plot_geophone.py (waveform, spectrogram, noise density) and
  fft_live.py (live spectrum) are older viewers for the plain ADS1256 stream.
- Any change to the CSV format must also update steplib.load_csv and live_view.py.

## Measured facts

- Electronics self-noise: 0.60 uV RMS, flat 25-30 nV/sqrt(Hz) (inputs shorted).
- Outdoor test S0045 (18.3 min on battery, no samples lost): quiet background 0.83 uV RMS in
  10-100 Hz, only about 3x the converter's own noise in that band. Steps 0.5-0.8 mV, but
  their energy peaked near 189 Hz because the geophone stood on hard soil: plant the spike.
- Known problem: every 8 KB card write puts about 3 uV pulses on the input (every 0.38 s,
  plus a 1.98 s cycle from the 2 s sync). They pass the walking rule and the rhythm detector.
  Fix in hardware (decoupling, separate SD supply and ground return). Test: set TXT_N to
  16384; if the pulse spacing doubles to 0.76 s, the writes are the cause.
- Two Nucleo boards died (9 V on E5V; later an STM32 shorted after transport). No loose
  jumper wires, no hot-plugging modules, series resistors on signal lines.

## Open work

1. Two-geophone logging: alternate the ADS1256 between AIN0-AIN1 (geophone A) and AIN2-AIN3
   (geophone B, own 1 kohm shunt, AIN3 biased at 1.65 V). Datasheet sequence: on DRDY, WREG
   MUX to the next pair, SYNC, WAKEUP, then RDATA (the previous pair's result). Cycling
   throughput: 837 Hz at DRATE 1000; 2165 Hz at DRATE 3750 (about 1080 samples/s per
   geophone, a bit noisier per reading). CSV would become sample,codeA,codeB,uvA,uvB.
2. Migrate the CubeMX project to the NUCLEO-F401RE (keep hspi1, hspi2, huart2, hi2c1, htim3
   and the labels ADS_CS, ADS_DRDY, SD_CS, SD_CD).
3. Plug-on PCB in KiCad: modules on sockets, separate 3.3 V LDO for the SD card, battery
   monitor divider into PA0 (ADC1_IN0), STOP (PC13) and RESET buttons.
4. Dataset over Christmas/January: walking lines at 5, 10 and 20 m from geophone A;
   geophone B behind A on a ~19 m twisted-pair cable.

## Working rules

- Keep interrupt handlers short: no SD writes or blocking UART in the DRDY or TIM3 ISRs.
- Don't change pin assignments, the CSV columns or the ADS1256 settings without saying so.
- The board can't be debugged remotely: print clear '#' status messages for every failure.
