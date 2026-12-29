#ifndef CALIBRATION_H
#define CALIBRATION_H

#include <stdint.h>

/* MOKO "PT100 Two-Point Calibration Procedure": gain is Q16, 65536 = x1 (p.9); offset in 0.01 ohm (p.1, p.9) */
#define CALIBRATION_DEFAULT_GAIN_Q16     65536   /* x1 = no change */
#define CALIBRATION_DEFAULT_OFFSET_X100  0

/* At boot: gain/offset from flash page B. No valid record (never calibrated): the defaults */
void calibration_load(void);

/* After calibration (0x43): save to flash page B and use from now on. 0 = ok, else negative errno */
int calibration_save(int32_t gain_q16, int32_t offset_x100);

/* The values in use now: loaded, saved or default */
void calibration_get(int32_t *gain_q16, int32_t *offset_x100);

#endif
