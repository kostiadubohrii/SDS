/*
 * geolog.h - log SM-24 geophones to CSV files on a microSD card
 * ADC: ADS1256 (24-bit, SPI) with one or two geophones, or ADS1115 (16-bit, I2C,
 * DFRobot board) with one. Pick them below.
 * See geolog.c for what it does and the CubeMX changes it needs.
 */
#ifndef GEOLOG_H
#define GEOLOG_H

#include "main.h"

#define GEO_ADC_ADS1256  1
#define GEO_ADC_ADS1115  2

/* ===== which ADC is wired up ===== */
#ifndef GEO_ADC
#define GEO_ADC  GEO_ADC_ADS1256
#endif

/* ===== how many geophones (ADS1256 only; the ADS1115 always logs one) =====
 * 2 = geophone A on AIN0-AIN1 and geophone B on AIN2-AIN3. The ADC switches
 *     between them, about 1030 samples/s each; CSV rows "sample,codeA,codeB".
 * 1 = geophone A only, 1000 samples/s; CSV rows "sample,code,microvolts" as before. */
#ifndef GEO_CHANNELS
#define GEO_CHANNELS  2
#endif
#if GEO_ADC == GEO_ADC_ADS1115
#undef  GEO_CHANNELS
#define GEO_CHANNELS  1
#endif
#if GEO_CHANNELS != 1 && GEO_CHANNELS != 2
#error "GEO_CHANNELS must be 1 or 2"
#endif

#if GEO_ADC == GEO_ADC_ADS1115

#if !defined(HAL_I2C_MODULE_ENABLED) || !defined(HAL_TIM_MODULE_ENABLED)
#error "The ADS1115 needs I2C1 and TIM3 turned on in CubeMX (see geolog.c). For the ADS1256, set GEO_ADC to GEO_ADC_ADS1256 in geolog.h."
#endif

/* Call once in main(), after all MX_..._Init() calls (USER CODE 2):
 *     Logger_Init(&hi2c1, &htim3);
 * I2C1 = the ADS1115 board, TIM3 = the sample clock (the code sets its rate). */
void Logger_Init(I2C_HandleTypeDef *ads_i2c, TIM_HandleTypeDef *tick_tim);

/* The sample-clock timer's interrupt. geolog.c already has a
 * HAL_TIM_PeriodElapsedCallback that calls this. Only if main.c has one too
 * (a timer as the HAL time base): set GEO_TIM_CALLBACK 0 in geolog.c and call
 * Logger_OnTimer(htim) inside the one in main.c. */
void Logger_OnTimer(TIM_HandleTypeDef *htim);

#else

/* Call once in main(), after all MX_..._Init() calls (USER CODE 2):
 *     Logger_Init(&hspi1);     SPI1 = ADS1256 */
void Logger_Init(SPI_HandleTypeDef *ads_spi);

/* Called from the ADS1256 DRDY interrupt (already wired up in geolog.c). */
void Logger_OnDrdy(void);

#endif

/* Call over and over in the while(1) loop (USER CODE 3). */
void Logger_Task(void);

/* One new sample from the ADC driver (interrupt context).
 * skipped = sample periods lost just before it (normally 0). */
void Logger_OnSample(int32_t code, uint32_t skipped);

#endif /* GEOLOG_H */
