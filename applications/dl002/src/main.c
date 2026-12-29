#include <zephyr/logging/log.h>
#include <stdint.h>
#include <stdbool.h>
#include <zephyr/kernel.h>          /* k_msleep() */
#include <zephyr/drivers/gpio.h>    /* button pin */
#include "app_config.h"             /* DL002_ADV_* settings */
#include "temperature.h"            /* temperature_init(), temperature_read() */
#include "ble.h"                    /* ble_init(), ble_set_temperature(), ble_set_battery(), ble_set_counter(), ble_adv_start() */
#include "battery.h"                /* battery_init(), battery_read_mv() */
#include "leds.h"                   /* leds_init(), leds_show() */
#include "calibration.h"            /* calibration_load() */
#include "calibration_uart.h"       /* calibration_uart_listen() */
#include <zephyr/dfu/mcuboot.h>     /* boot_is_img_confirmed(), boot_write_img_confirmed() */
#include <app_version.h>            /* APP_VERSION_STRING, from the VERSION file */
#include <zephyr/storage/flash_map.h> /* flash_area_open(), _read(), _erase(), _write() */
#include <zephyr/random/random.h>  /* sys_rand32_get() */

LOG_MODULE_REGISTER(main);

/* Button pin info from the devicetree (alias "sw0" -> PB01, active low, pull-up) */
static const struct gpio_dt_spec button = GPIO_DT_SPEC_GET(DT_ALIAS(sw0), gpios);

/* Holds our callback registration (Zephyr needs this to remember who to call) */
static struct gpio_callback button_cb;

/* Given by the button interrupt: wakes wait_for_button_hold() or the main loop's sleep */
static K_SEM_DEFINE(button_sem, 0, 1);

/* Called by Zephyr the instant the button is pressed (runs in interrupt context) */
static void button_pressed(const struct device *dev, struct gpio_callback *cb, uint32_t pins)
{
	k_sem_give(&button_sem);
}

/* Sleep (EM2) until the button is held for DL002_BUTTON_HOLD_MS. A shorter press goes back to sleep */
static void wait_for_button_hold(void)
{
	LOG_INF("Sleeping: hold the button %d ms to start", DL002_BUTTON_HOLD_MS);

	while (1) {
		/* Nothing to do until the button interrupt, so the chip sleeps (EM2) here */
		k_sem_take(&button_sem, K_FOREVER);

		int64_t pressed_at_ms = k_uptime_get();

		while (gpio_pin_get_dt(&button) == 1) {
			if (k_uptime_get() - pressed_at_ms >= DL002_BUTTON_HOLD_MS) {
				LOG_INF("Button held, starting");
				return;
			}
			k_msleep(DL002_BUTTON_POLL_MS);
		}
	}
}

/* What a press turned out to be */
enum button_press {
	BUTTON_NOISE,   /* not down any more after DL002_BUTTON_DEBOUNCE_MS: contact bounce, ignore */
	BUTTON_CLICK,   /* let go before DL002_BUTTON_HOLD_MS */
	BUTTON_HOLD,    /* down for DL002_BUTTON_HOLD_MS (returns while still held) */
};

/* Call right after the button interrupt: waits until the button is let go or held long enough */
static enum button_press read_button_press(void)
{
	int64_t pressed_at_ms = k_uptime_get();

	k_msleep(DL002_BUTTON_DEBOUNCE_MS);
	if (gpio_pin_get_dt(&button) == 0) {
		return BUTTON_NOISE;
	}

	while (gpio_pin_get_dt(&button) == 1) {
		if (k_uptime_get() - pressed_at_ms >= DL002_BUTTON_HOLD_MS) {
			return BUTTON_HOLD;
		}
		k_msleep(DL002_BUTTON_POLL_MS);
	}
	return BUTTON_CLICK;
}

/* "storage" flash partition (dl002.dts, 0x7C000, 16 KB) = two 8 KB flash pages:
 *   page A (0x7C000): activation flag, its first word
 *   page B (0x7E000): calibration gain + offset (later); sleep/activate never erase it
 * Erased flash (FF FF FF FF) = brand-new tape, or put back to sleep (save_sleeping())
 */
#define ACTIVATED_MAGIC  0x41435456   /* "ACTV" */
#define STORAGE_FLAG_PAGE_SIZE  0x2000  /* 8 KB = FLASH_PAGE_SIZE (efr32bg22c224f512gm32.h:280) */

/* true if this tape was activated before. If the flash can't be read: false (sleeps, safe side) */
static bool is_activated(void)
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
static void save_activated(void)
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
static void save_sleeping(void)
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

/* After a firmware update the new firmware runs "on trial": if the device resets before this
 * is called, MCUboot puts the old firmware back. Does nothing on normal boots.
 */
static void confirm_firmware(void)
{
	if (boot_is_img_confirmed()) {
		return;
	}

	int err = boot_write_img_confirmed();

	if (err) {
		LOG_ERR("Firmware confirm FAILED (err %d)", err);
		return;
	}
	LOG_INF("New firmware v%s confirmed", APP_VERSION_STRING);
}

/* Asleep (EM2) until the button is held DL002_BUTTON_HOLD_MS, then green flashes and "awake" is saved */
static void wake_on_button_hold(void)
{
	wait_for_button_hold();
	leds_show(LED_GREEN, DL002_LED_WAKE_ON_MS, DL002_LED_WAKE_OFF_MS, DL002_LED_WAKE_FLASHES);
	save_activated();
}

/* Button held while running: radio off, phone dropped, red LED, "asleep" saved */
static void go_to_sleep(void)
{
	LOG_INF("Button held: going to sleep");
	ble_adv_stop();
	ble_disconnect();
	leds_show(LED_RED, DL002_LED_SLEEP_MS, 0, 1);
	save_sleeping();
}

/* Awake: connectable window, then a reading every minute and advertising every cycle.
 * A click lights the green LED. Returns when the button is held DL002_BUTTON_HOLD_MS
 */
static void run_until_button_hold(void)
{
	/* The counter counts from here (uptime also includes the time asleep) */
	int64_t started_ms = k_uptime_get();

	/* Connectable for DL002_CONNECTABLE_WINDOW_MS after waking, so a phone can connect */
	if (ble_adv_start_connectable() == 0) {
		k_msleep(DL002_CONNECTABLE_WINDOW_MS);
		ble_adv_stop();
	}

	/* BLE works, so a phone could connect and send the next update: keep this firmware */
	confirm_firmware();

	LOG_INF("Advertising %d ms (packet every %d ms) every %d ms +/- %d ms",
	    DL002_ADV_DURATION_MS, DL002_ADV_INTERVAL_MS, DL002_ADV_CYCLE_MS, DL002_ADV_JITTER_MS);

	int64_t last_reading_ms = 0;
	bool first_reading = true;

	/* Forget presses from before the loop (the wake-up hold bounces when let go) */
	k_sem_reset(&button_sem);

	while (1) {
		/* Temperature: a new reading on the first cycle, then once a minute has passed */
		if (first_reading || k_uptime_get() - last_reading_ms >= DL002_TEMP_MEASURE_INTERVAL_MS) {
			/* 0.01 °C, or TEMP_NO_READING (0x8000) if there is no valid reading */
			int16_t temp_centi_celsius = temperature_read();

			ble_set_temperature(temp_centi_celsius);
			ble_set_battery(battery_read_mv());

			last_reading_ms = k_uptime_get();
			first_reading = false;
		}

		/* Counter: whole minutes since wake-up. Wraps to 00 00 after 65535 (~45.5 days) */
		ble_set_counter((uint16_t)((k_uptime_get() - started_ms) / (MSEC_PER_SEC * SEC_PER_MIN)));

		/* Advertising: every cycle, with the latest temperature. On failure it prints why */
		ble_adv_start();

		/* Sleep until the next cycle (the alarm stops advertising meanwhile; CONFIG_PM puts the chip
		 * in EM2). A button press ends the sleep early
		 */
		uint32_t sleep_ms = DL002_ADV_CYCLE_MS - DL002_ADV_JITTER_MS + sys_rand32_get() % (2 * DL002_ADV_JITTER_MS + 1);

		if (k_sem_take(&button_sem, K_MSEC(sleep_ms)) == 0) {
			enum button_press press = read_button_press();

			if (press == BUTTON_HOLD) {
				return;
			}
			if (press == BUTTON_CLICK) {
				LOG_INF("Button click: green LED %d ms", DL002_LED_CLICK_MS);
				leds_show(LED_GREEN, DL002_LED_CLICK_MS, 0, 1);
			}
		}
	}
}

int main(void)
{
	LOG_INF("S05TP firmware v%s", APP_VERSION_STRING);

	if (leds_init() != 0) {
		return 0;
	}

	if (!gpio_is_ready_dt(&button)) {
		LOG_ERR("Button GPIO not ready");
		return 0;
	}

	/* Make the pin an input (pull-up comes from the DTS flags) */
	gpio_pin_configure_dt(&button, GPIO_INPUT);

	/* Interrupt when the button becomes "active" = pressed */
	gpio_pin_interrupt_configure_dt(&button, GPIO_INT_EDGE_TO_ACTIVE);

	/* Tell Zephyr: on an interrupt for this pin, call button_pressed() */
	gpio_init_callback(&button_cb, button_pressed, BIT(button.pin));
	gpio_add_callback(button.port, &button_cb);

	/* On failure it prints why, and every temperature_read() gives TEMP_NO_READING */
	temperature_init();

	/* On failure it prints why, and every battery_read_mv() gives BATTERY_NO_READING */
	battery_init();

	/* Gain/offset from the factory calibration (flash page B), or x1 / 0 if never calibrated */
	calibration_load();

	/* Factory calibration: MOKO's PC tool can talk to us over UART for a while, then the UART is off */
	calibration_uart_listen();

	/* Brand-new tape, or put to sleep last time: asleep until the button is held.
	 * Activated (any reset since, battery out and in, DFU update): run straight away
	 */
	if (is_activated()) {
		LOG_INF("Activated before: starting");
	} else {
		wake_on_button_hold();
	}

	/* On failure it prints why; without Bluetooth there is nothing to do */
	if (ble_init() != 0) {
		return 0;
	}

	/* Awake -> held 3 s -> asleep -> held 3 s -> awake ... */
	while (1) {
		run_until_button_hold();
		go_to_sleep();
		wake_on_button_hold();
	}

	return 0;
}
