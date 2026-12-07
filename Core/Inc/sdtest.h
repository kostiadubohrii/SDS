/*
 * sdtest.h - minimal microSD test, no ADC needed.
 * Press the blue button (B1) -> the card is started and an empty CSV file is created.
 */
#ifndef SDTEST_H
#define SDTEST_H

#include "main.h"

void SDTest_Init(void);   /* call once in USER CODE 2 */
void SDTest_Task(void);   /* call over and over in USER CODE 3 */

#endif /* SDTEST_H */
