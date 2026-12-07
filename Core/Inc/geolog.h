/*
 * geolog.h - log one SM-24 geophone (ADS1256) to CSV files on a microSD card
 * See geolog.c for what it does and the CubeMX changes it needs.
 */
#ifndef GEOLOG_H
#define GEOLOG_H

#include "main.h"

/* Call once in main(), after all MX_..._Init() calls (USER CODE 2).
 * Starts the ADS1256 and prints its status to the serial port. */
void Logger_Init(SPI_HandleTypeDef *ads_spi);

/* Call over and over in the while(1) loop (USER CODE 3). */
void Logger_Task(void);

/* Called from the ADS1256 DRDY interrupt (already wired up in geolog.c). */
void Logger_OnDrdy(void);

#endif /* GEOLOG_H */
