/*
 * Activation flag. "storage" flash partition (dl002.dts, 0x7C000, 16 KB) = two 8 KB flash pages:
 *   page A (0x7C000): activation flag, its first word
 *   page B (0x7E000): calibration gain + offset (calibration.c); sleep/activate never erase it
 * Erased flash (FF FF FF FF) = brand-new tape, or put back to sleep (save_sleeping())
 */
#include <stdint.h>
#include <zephyr/logging/log.h>
#include <zephyr/storage/flash_map.h> /* flash_area_open(), _read(), _erase(), _write() */
#include "activation.h"

LOG_MODULE_REGISTER(activation);

#define ACTIVATED_MAGIC  0x41435456   /* "ACTV" */
#define STORAGE_FLAG_PAGE_SIZE  0x2000  /* 8 KB = FLASH_PAGE_SIZE (efr32bg22c224f512gm32.h:280) */

/* true if this tape was activated before. If the flash can't be read: false (sleeps, safe side) */
bool is_activated(void)
{
	const struct flash_area *storage;
	uint32_t flag = 0;

	int err = flash_area_open(FIXED_PARTITION_ID(storage_partition), &storage);

	if (err) {
		LOG_ERR("Activation flag: storage open FAILED (err %d)", err);
		return false;
	}
	err = flash_area_read(storage, 0, &flag, sizeof(flag));
	flash_area_close(storage);
	if (err) {
		LOG_ERR("Activation flag: read FAILED (err %d)", err);
		return false;
	}
	return flag == ACTIVATED_MAGIC;
}

/* Remember the activation: erase page A (it may hold old data), then write the flag */
void save_activated(void)
{
	const struct flash_area *storage;
	const uint32_t flag = ACTIVATED_MAGIC;

	int err = flash_area_open(FIXED_PARTITION_ID(storage_partition), &storage);

	if (err) {
		LOG_ERR("Activation flag: storage open FAILED (err %d)", err);
		return;
	}
	err = flash_area_erase(storage, 0, STORAGE_FLAG_PAGE_SIZE); /* page A only: keeps page B */
	if (err == 0) {
		err = flash_area_write(storage, 0, &flag, sizeof(flag));
	}
	flash_area_close(storage);
	if (err) {
		LOG_ERR("Activation flag: save FAILED (err %d)", err);
		return;
	}
	LOG_INF("Activated: saved in flash");
}

/* Put to sleep: erase page A, so if the chip ever resets while asleep it stays asleep */
void save_sleeping(void)
{
	const struct flash_area *storage;

	int err = flash_area_open(FIXED_PARTITION_ID(storage_partition), &storage);

	if (err) {
		LOG_ERR("Sleep flag: storage open FAILED (err %d)", err);
		return;
	}
	err = flash_area_erase(storage, 0, STORAGE_FLAG_PAGE_SIZE); /* page A only: keeps page B */
	flash_area_close(storage);
	if (err) {
		LOG_ERR("Sleep flag: save FAILED (err %d)", err);
		return;
	}
	LOG_INF("Sleeping: saved in flash");
}
