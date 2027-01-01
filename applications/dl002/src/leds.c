#include <errno.h>                  /* ENODEV */
#include <zephyr/kernel.h>          /* k_work, k_spinlock */
#include <zephyr/drivers/gpio.h>    /* gpio_pin_set_dt() */
#include <zephyr/logging/log.h>
#include "leds.h"

LOG_MODULE_REGISTER(leds);

/* LED pin info from the devicetree (dl002.dts) */
static const struct gpio_dt_spec led_green = GPIO_DT_SPEC_GET(DT_ALIAS(led0), gpios);
static const struct gpio_dt_spec led_red   = GPIO_DT_SPEC_GET(DT_ALIAS(led1), gpios);

/* The pattern now running. leds_show() (main, Bluetooth) and the timer both use these,
 * so the lock stops one changing them while the other is reading them
 */
static struct k_spinlock pattern_lock;
static const struct gpio_dt_spec *pattern_led = &led_green;
static uint32_t pattern_on_ms;
static uint32_t pattern_off_ms;
static uint8_t  pattern_flash_count;
static uint16_t pattern_step;   /* 0 = new pattern; even = LED on next, odd = LED off next */

static void led_step_handler(struct k_work *work);
static K_WORK_DELAYABLE_DEFINE(led_step_work, led_step_handler);

/* One step of the pattern: LED on or off, then set the timer for the next step */
static void led_step_handler(struct k_work *work)
{
	ARG_UNUSED(work);

	k_spinlock_key_t key = k_spin_lock(&pattern_lock);

	/* New pattern: first turn off whatever the last one left on */
	if (pattern_step == 0) {
		gpio_pin_set_dt(&led_green, 0);
		gpio_pin_set_dt(&led_red, 0);
	}

	/* LED_FLASH_FOREVER: keeps going until leds_stop_blinking() */
	bool forever = (pattern_flash_count == LED_FLASH_FOREVER);

	/* All flashes shown (or flash_count 0 = just off) */
	if (!forever && pattern_step >= 2 * pattern_flash_count) {
		k_spin_unlock(&pattern_lock, key);
		return;
	}

	bool turn_on = (pattern_step % 2 == 0);

	gpio_pin_set_dt(pattern_led, turn_on ? 1 : 0);
	pattern_step++;

	uint32_t next_step_ms = turn_on ? pattern_on_ms : pattern_off_ms;
	bool finished = !forever && (pattern_step >= 2 * pattern_flash_count);

	k_spin_unlock(&pattern_lock, key);

	if (!finished) {
		k_work_schedule(&led_step_work, K_MSEC(next_step_ms));
	}
}

int leds_init(void)
{
	if (!gpio_is_ready_dt(&led_green) || !gpio_is_ready_dt(&led_red)) {
		LOG_ERR("LED GPIO not ready");
		return -ENODEV;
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
	return 0;
}

void leds_show(enum led_color color, uint32_t on_ms, uint32_t off_ms, uint8_t flash_count)
{
	k_spinlock_key_t key = k_spin_lock(&pattern_lock);

	pattern_led = (color == LED_RED) ? &led_red : &led_green;
	pattern_on_ms = on_ms;
	pattern_off_ms = off_ms;
	pattern_flash_count = flash_count;
	pattern_step = 0;

	k_spin_unlock(&pattern_lock, key);

	/* Run the first step now, in place of any pattern still running */
	k_work_reschedule(&led_step_work, K_NO_WAIT);
}

void leds_stop_blinking(void)
{
	k_spinlock_key_t key = k_spin_lock(&pattern_lock);
	bool blinking = (pattern_flash_count == LED_FLASH_FOREVER);

	/* Checked and changed under the lock, so a pattern started meanwhile is never cut off */
	if (blinking) {
		pattern_flash_count = 0;   /* flash_count 0 = both LEDs off */
		pattern_step = 0;
	}
	k_spin_unlock(&pattern_lock, key);

	if (blinking) {
		k_work_reschedule(&led_step_work, K_NO_WAIT);
	}
}
