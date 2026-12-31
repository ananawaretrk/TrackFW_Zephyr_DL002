#ifndef CALIBRATION_H
#define CALIBRATION_H

#include <stdint.h>
#include <stdbool.h>

/* MOKO "PT100 Two-Point Calibration Procedure": gain is Q16, 65536 = x1 (p.9); offset in 0.01 ohm (p.1, p.9) */
#define CALIBRATION_DEFAULT_GAIN_Q16     65536   /* x1 = no change */
#define CALIBRATION_DEFAULT_OFFSET_X100  0

/* At boot: gain/offset from flash page B. No valid record (never calibrated): the defaults */
void calibration_load(void);

/* After calibration (0x43): save to flash page B, read it back, use from now on.
 * 0 = saved and read back ok, else negative errno */
int calibration_save(int32_t gain_q16, int32_t offset_x100);

/* The values in use now: loaded, saved or default */
void calibration_get(int32_t *gain_q16, int32_t *offset_x100);

/* Corrects a measured resistance in ohm with the gain/offset in use (MOKO doc §5):
 * R x gain / 65536 + offset / 100. Float: same formula, keeps the fraction */
float calibration_apply(float r_ohm);

/* 0x43: MOKO's gain/offset maths (PT100_Calibration.c:13-44). All resistances in 0.01 ohm.
 * false = the RH reading is not >= 0.20 ohm above the R0 reading, or a result doesn't fit 32 bits
 */
bool calibration_calculate(uint32_t r0_nominal_x100, uint32_t rh_nominal_x100,
			   uint32_t r0_measured_x100, uint32_t rh_measured_x100,
			   int32_t *gain_q16, int32_t *offset_x100);

#endif
