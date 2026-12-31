/*
 * Temperature: the HCT6911 ADC (hct6911.c), the PT100 maths (pt100.c) and MOKO's
 * calibration (calibration.c) put together.
 * Gives the temperature in 0.01 °C, or TEMP_NO_READING.
 */

#include <zephyr/logging/log.h>
#include <stdbool.h>
#include <errno.h>       /* EIO */
#include <math.h>        /* lroundf() */
#include <stdlib.h>      /* abs() */
#include "hct6911.h"     /* temperature ADC (PT100 front end) */
#include "pt100.h"       /* code -> ohm -> °C */
#include "calibration.h" /* calibration_apply(): MOKO's gain/offset */
#include "temperature.h"

LOG_MODULE_REGISTER(temperature);

static bool adc_ready;   /* false until temperature_init() succeeds */

/* Temperature ADC (powered from boot, see adc_3v3 in dl002.dts): init, wake, reset,
 * configure for the PT100, then sleep until the first reading.
 * Wake first: after a reset without a power cycle (e.g. flashing), the HCT6911 can still be
 * asleep from the previous run, and a sleeping HCT6911 ignores a reset ([HCT] p.20).
 * Stops at the first failing step; that function prints why.
 * Returns 0 on success, -EIO if any step failed (temperature_read() then always gives
 * TEMP_NO_READING).
 */
int temperature_init(void)
{
	adc_ready = (hct6911_init() == 0) &&
		    (hct6911_wake() == 0) &&
		    (hct6911_reset() == 0) &&
		    (hct6911_setup_pt100() == 0) &&
		    (hct6911_sleep() == 0);

	if (!adc_ready) {
		LOG_ERR("HCT6911 not ready: no temperature readings");
		return -EIO;
	}
	return 0;
}

/* One PT100 reading: wake the HCT6911, turn the excitation current back on (setup_pt100),
 * read, put it back to sleep. Gives the MEASURED resistance in ohm (not calibrated).
 * Returns false on any failure, or if it is outside the probe's range (probe unplugged
 * or shorted). The reason is already printed.
 */
static bool read_pt100(float *r_ohm)
{
	if (!adc_ready) {
		return false;
	}

	int32_t pt100_code;
	bool reading_ok = (hct6911_wake() == 0) &&
			  (hct6911_setup_pt100() == 0) &&
			  (hct6911_read_raw(&pt100_code) == 0);

	/* Back to sleep (< 1 uA) even if the reading failed */
	hct6911_sleep();

	if (!reading_ok) {
		return false;
	}

	*r_ohm = pt100_code_to_ohm(pt100_code);

	/* Probe check only: a temperature outside the rated range = unplugged or shorted */
	float temp_c = pt100_ohm_to_celsius(*r_ohm);

	if (temp_c < PT100_MIN_CELSIUS || temp_c > PT100_MAX_CELSIUS) {
		/* For the logs: whole numbers, no %f (printing floats costs ~5 KB of flash) */
		int r_milliohm = (int)lroundf(*r_ohm * 1000.0f);
		int r_milliohm_abs = abs(r_milliohm);

		LOG_WRN("PT100 out of range: R = %s%d.%03d ohm (probe unplugged or shorted?)",
		        (r_milliohm < 0) ? "-" : "", r_milliohm_abs / 1000, r_milliohm_abs % 1000);
		return false;
	}
	return true;
}

/* Calibrated temperature in 0.01 °C, or TEMP_NO_READING on any failure (already printed) */
int16_t temperature_read(void)
{
	float r_measured_ohm;

	if (!read_pt100(&r_measured_ohm)) {
		return TEMP_NO_READING;
	}

	/* MOKO's two-point calibration (0x42/0x43, doc §5). Never calibrated: x1 / 0 = unchanged */
	float r_ohm = calibration_apply(r_measured_ohm);
	float temp_c = pt100_ohm_to_celsius(r_ohm);

	/* Probe range again, on the corrected value, as MOKO's code does (PT100_Temp_handler.c:122):
	 * a bad calibration gives no reading instead of a wrong one (or a 16-bit overflow).
	 * Written as "not in range" so NaN (R above ~761 ohm: sqrtf of a negative) fails too */
	if (!(temp_c >= PT100_MIN_CELSIUS && temp_c <= PT100_MAX_CELSIUS)) {
		LOG_WRN("PT100 out of range after calibration");
		return TEMP_NO_READING;
	}

	/* 23.40 °C -> 2340 (rounded, so 23.3999 doesn't become 2339) */
	int16_t temp_centi_celsius = (int16_t)lroundf(temp_c * 100.0f);
	int temp_abs = abs(temp_centi_celsius);
	/* In range R is always positive (60.26 ... 183.19 ohm) */
	int r_milliohm = (int)lroundf(r_ohm * 1000.0f);
	int r_measured_milliohm = (int)lroundf(r_measured_ohm * 1000.0f);

	LOG_INF("PT100 R = %d.%03d ohm (measured %d.%03d), T = %s%d.%02d C",
	        r_milliohm / 1000, r_milliohm % 1000,
	        r_measured_milliohm / 1000, r_measured_milliohm % 1000,
	        (temp_centi_celsius < 0) ? "-" : "", temp_abs / 100, temp_abs % 100);
	return temp_centi_celsius;
}

/* PT100 resistance in 0.01 ohm (100.00 ohm -> 10000), NOT corrected by the calibration:
 * MOKO's 0x45 and the calibration itself need the measured value.
 * In range it is 6026 ... 18319 (60.26 ohm at -100 °C, 183.19 ohm at 220 °C): fits 16 bits.
 * Returns 0 if there is no valid reading (as MOKO's firmware: 0 = probe disconnected).
 */
uint16_t temperature_read_ohm_x100(void)
{
	float r_ohm;

	if (!read_pt100(&r_ohm)) {
		return 0;
	}
	return (uint16_t)lroundf(r_ohm * 100.0f);
}
