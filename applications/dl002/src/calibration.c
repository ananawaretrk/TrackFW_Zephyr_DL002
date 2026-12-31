/*
 * PT100 calibration values in flash page B (see activation.c: storage = page A flag + page B calibration).
 * Record: gain, offset, then the magic word. The magic is written last, so a power cut halfway
 * through a save leaves no magic -> defaults are used, never half a record.
 */
#include <stddef.h>                    /* offsetof() */
#include <string.h>                    /* memcmp(): read-back check */
#include <errno.h>                     /* EIO */
#include <zephyr/logging/log.h>
#include <zephyr/storage/flash_map.h>  /* flash_area_open(), _read(), _erase(), _write() */
#include "calibration.h"

LOG_MODULE_REGISTER(calibration);

#define CALIBRATION_PAGE_OFFSET  0x2000      /* page B: right after page A (activation.c STORAGE_FLAG_PAGE_SIZE) */
#define CALIBRATION_PAGE_SIZE    0x2000      /* 8 KB = one flash page (erase-block-size, xg22.dtsi:274) */
#define CALIBRATION_MAGIC        0x43414C42  /* "CALB" */
#define CALIBRATION_MIN_SPAN_X100  20          /* 0.20 ohm (MOKO HCT69_GAIN_MIN_R_SPAN) */

/* Page B must stay inside the storage partition (dl002.dts) */
BUILD_ASSERT(CALIBRATION_PAGE_OFFSET + CALIBRATION_PAGE_SIZE <= FIXED_PARTITION_SIZE(storage_partition),
	     "calibration page is outside the storage partition");

/* Layout of the 12 bytes at the start of page B (0x7E000) */
struct calibration_record {
	int32_t gain_q16;     /* +0: 65536 = x1 */
	int32_t offset_x100;  /* +4: 0.01 ohm */
	uint32_t magic;       /* +8: CALIBRATION_MAGIC, written last */
};

/* The values in use now (RAM copy): x1 / 0 until calibration_load() or calibration_save() replaces them */
static int32_t gain_in_use_q16 = CALIBRATION_DEFAULT_GAIN_Q16;
static int32_t offset_in_use_x100 = CALIBRATION_DEFAULT_OFFSET_X100;

/* Boot: read page B. Valid record ("CALB" magic) -> use its gain/offset.
 * Blank, test data or a half-finished save -> keep x1 / 0
 */
void calibration_load(void)
{
	const struct flash_area *storage;
	struct calibration_record record;

	int err = flash_area_open(FIXED_PARTITION_ID(storage_partition), &storage);

	if (err == 0) {
		err = flash_area_read(storage, CALIBRATION_PAGE_OFFSET, &record, sizeof(record));
		flash_area_close(storage);
	}
	if (err) {
		LOG_ERR("Calibration: read FAILED (err %d), using gain x1, offset 0", err);
		return;
	}
	if (record.magic != CALIBRATION_MAGIC) {
		LOG_INF("Calibration: none saved, using gain x1, offset 0");
		return;
	}
	gain_in_use_q16 = record.gain_q16;
	offset_in_use_x100 = record.offset_x100;
	LOG_INF("Calibration: gain %d (65536 = x1), offset %d (0.01 ohm)", gain_in_use_q16, offset_in_use_x100);
}

/* After calibration (0x43): erase page B, write gain + offset, then the magic last.
 * On success the new values are used from now on
 */
int calibration_save(int32_t gain_q16, int32_t offset_x100)
{
	const struct flash_area *storage;
	const struct calibration_record record = {
		.gain_q16 = gain_q16,
		.offset_x100 = offset_x100,
		.magic = CALIBRATION_MAGIC,
	};
	const size_t values_size = offsetof(struct calibration_record, magic);   /* gain + offset = 8 bytes */

	int err = flash_area_open(FIXED_PARTITION_ID(storage_partition), &storage);

	if (err) {
		LOG_ERR("Calibration: storage open FAILED (err %d)", err);
		return err;
	}
	err = flash_area_erase(storage, CALIBRATION_PAGE_OFFSET, CALIBRATION_PAGE_SIZE);   /* page B only */
	if (err == 0) {
		err = flash_area_write(storage, CALIBRATION_PAGE_OFFSET, &record, values_size);
	}
	if (err == 0) {   /* magic last (see top of file) */
		err = flash_area_write(storage, CALIBRATION_PAGE_OFFSET + values_size, &record.magic, sizeof(record.magic));
	}
	if (err == 0) {   /* read back: "saved" only if flash really holds it (doc: AA = written to Flash) */
		struct calibration_record saved;

		err = flash_area_read(storage, CALIBRATION_PAGE_OFFSET, &saved, sizeof(saved));
		if (err == 0 && memcmp(&saved, &record, sizeof(record)) != 0) {
			err = -EIO;
		}
	}
	flash_area_close(storage);
	if (err) {
		LOG_ERR("Calibration: save FAILED (err %d)", err);
		return err;
	}
	gain_in_use_q16 = gain_q16;
	offset_in_use_x100 = offset_x100;
	LOG_INF("Calibration: saved gain %d, offset %d", gain_q16, offset_x100);
	return 0;
}

/* Gives the gain/offset in use now: for the 0x44 reply */
void calibration_get(int32_t *gain_q16, int32_t *offset_x100)
{
	*gain_q16 = gain_in_use_q16;
	*offset_x100 = offset_in_use_x100;
}

float calibration_apply(float r_ohm)
{
	return r_ohm * (float)gain_in_use_q16 / 65536.0f + (float)offset_in_use_x100 / 100.0f;
}

/* MOKO's hct69_gain_calibration_finish() (PT100_Calibration.c:13-44): same checks, types and maths */
bool calibration_calculate(uint32_t r0_nominal_x100, uint32_t rh_nominal_x100,
			   uint32_t r0_measured_x100, uint32_t rh_measured_x100,
			   int32_t *gain_q16, int32_t *offset_x100)
{
	if (rh_measured_x100 <= r0_measured_x100 ||
	    rh_measured_x100 - r0_measured_x100 < CALIBRATION_MIN_SPAN_X100) {
		LOG_ERR("Calibration: bad span (R0 %u, RH %u)", r0_measured_x100, rh_measured_x100);
		return false;
	}
	int64_t gain64 = ((int64_t)(rh_nominal_x100 - r0_nominal_x100) * 65536) /
			 (int64_t)(rh_measured_x100 - r0_measured_x100);

	if (gain64 > INT32_MAX || gain64 < INT32_MIN) {
		return false;
	}
	int32_t gain = (int32_t)gain64;
	int64_t offset64 = (int64_t)r0_nominal_x100 - (((int64_t)r0_measured_x100 * gain) / 65536);

	if (offset64 > INT32_MAX || offset64 < INT32_MIN) {
		return false;
	}
	*gain_q16 = gain;
	*offset_x100 = (int32_t)offset64;
	return true;
}
