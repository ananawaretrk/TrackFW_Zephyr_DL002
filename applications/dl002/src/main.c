#include <zephyr/logging/log.h>
#include <stdint.h>
#include <stdbool.h>
#include <zephyr/kernel.h>          /* k_msleep() */
#include <zephyr/drivers/gpio.h>    /* GPIO / LED functions */
#include "app_config.h"             /* DL002_ADV_* settings */
#include "temperature.h"            /* temperature_init(), temperature_read() */
#include "ble.h"                    /* ble_init(), ble_set_temperature(), ble_set_battery(), ble_set_counter(), ble_adv_start() */
#include "battery.h"                /* battery_init(), battery_read_mv() */
#include <zephyr/dfu/mcuboot.h>     /* boot_is_img_confirmed(), boot_write_img_confirmed() */
#include <app_version.h>            /* APP_VERSION_STRING, from the VERSION file */
#include <zephyr/storage/flash_map.h> /* flash_area_open(), _read(), _erase(), _write() */
#include <zephyr/random/random.h>  /* sys_rand32_get() */

LOG_MODULE_REGISTER(main);

/* LED pin info from the devicetree (dl002.dts) */
static const struct gpio_dt_spec led_green = GPIO_DT_SPEC_GET(DT_ALIAS(led0), gpios);
static const struct gpio_dt_spec led_red   = GPIO_DT_SPEC_GET(DT_ALIAS(led1), gpios);

/* Runs DL002_LED_BLINK_MS after a blink starts: green LED off */
static void led_off_handler(struct k_work *work)
{
	ARG_UNUSED(work);
	gpio_pin_set_dt(&led_green, 0);
}
static K_WORK_DELAYABLE_DEFINE(led_off_work, led_off_handler);

/* Button pin info from the devicetree (alias "sw0" -> PB01, active low, pull-up) */
static const struct gpio_dt_spec button = GPIO_DT_SPEC_GET(DT_ALIAS(sw0), gpios);

/* Holds our callback registration (Zephyr needs this to remember who to call) */
static struct gpio_callback button_cb;

/* Given by the button interrupt: wakes wait_for_button_hold() */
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

/* Activation flag: the first word of the "storage" flash partition (dl002.dts, 0x7C000).
 * Erased flash (FF FF FF FF) = brand-new tape. Only a mass erase clears it again
 */
#define ACTIVATED_MAGIC  0x41435456   /* "ACTV" */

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

/* Remember the activation: erase the storage partition (it may hold old data), then write the flag */
static void save_activated(void)
{
	const struct flash_area *storage;
	const uint32_t flag = ACTIVATED_MAGIC;

	int err = flash_area_open(FIXED_PARTITION_ID(storage_partition), &storage);

	if (err) {
		LOG_ERR("Activation flag: storage open FAILED (err %d)", err);
		return;
	}
	err = flash_area_erase(storage, 0, storage->fa_size);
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

int main(void)
{
	LOG_INF("DL002 firmware v%s", APP_VERSION_STRING);

	if (!gpio_is_ready_dt(&led_green) || !gpio_is_ready_dt(&led_red)) {
		LOG_ERR("LED GPIO not ready");
		return 0;
	}

	/* Both pins are outputs, both LEDs off (each one lit costs mA) */
	int err = gpio_pin_configure_dt(&led_green, GPIO_OUTPUT_INACTIVE);

	if (err) {
		LOG_ERR("Green LED pin configure FAILED (err %d)", err);
	}

	err = gpio_pin_configure_dt(&led_red, GPIO_OUTPUT_INACTIVE);
	if (err) {
		LOG_ERR("Red LED pin configure FAILED (err %d)", err);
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

	/* Brand-new tape: sleep until the button is held, then remember it in flash.
	 * Activated before (any reset since, battery out and in, DFU update): run straight away
	 */
	if (is_activated()) {
		LOG_INF("Activated before: starting");
	} else {
		wait_for_button_hold();
		save_activated();
	}

	/* The counter counts from here (uptime also includes the time asleep) */
	int64_t started_ms = k_uptime_get();

	/* On failure it prints why; without Bluetooth there is nothing to do */
	if (ble_init() != 0) {
		return 0;
	}

	/* Connectable for DL002_CONNECTABLE_WINDOW_MS after power-on, so a phone can connect.
	 * Green LED on the whole time, so you can see the window
	 */
	if (ble_adv_start_connectable() == 0) {
		gpio_pin_set_dt(&led_green, 1);
		k_msleep(DL002_CONNECTABLE_WINDOW_MS);
		ble_adv_stop();
		gpio_pin_set_dt(&led_green, 0);
	}

	/* BLE works, so a phone could connect and send the next update: keep this firmware */
	confirm_firmware();

	LOG_INF("Advertising %d ms (packet every %d ms) every %d ms",
	        DL002_ADV_DURATION_MS, DL002_ADV_INTERVAL_MS, DL002_ADV_CYCLE_MS);

	int64_t last_reading_ms = 0;
	bool first_reading = true;

	while (1) {
		/* Temperature: a new reading on the first cycle, then once a minute has passed */
		if (first_reading || k_uptime_get() - last_reading_ms >= DL002_TEMP_MEASURE_INTERVAL_MS) {
			/* 0.01 °C, or TEMP_NO_READING (0x8000) if there is no valid reading */
			int16_t temp_centi_celsius = temperature_read();

			ble_set_temperature(temp_centi_celsius);
			ble_set_battery(battery_read_mv());

			/* Blink after the reading (LED on would pull the battery voltage down); the alarm turns it off */
			gpio_pin_set_dt(&led_green, 1);
			k_work_schedule(&led_off_work, K_MSEC(DL002_LED_BLINK_MS));

			last_reading_ms = k_uptime_get();
			first_reading = false;
		}

		/* Counter: whole minutes since wake-up. Wraps to 00 00 after 65535 (~45.5 days) */
		ble_set_counter((uint16_t)((k_uptime_get() - started_ms) / (MSEC_PER_SEC * SEC_PER_MIN)));

		/* Advertising: every cycle, with the latest temperature. On failure it prints why */
		ble_adv_start();

		/* The alarm stops advertising during this sleep; CONFIG_PM puts the chip in EM2 */
		k_msleep(DL002_ADV_CYCLE_MS + sys_rand32_get() % (DL002_ADV_JITTER_MS + 1));
	}

	return 0;
}
