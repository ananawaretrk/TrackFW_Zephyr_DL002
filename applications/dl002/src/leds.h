#ifndef LEDS_H
#define LEDS_H

#include <stdint.h>

enum led_color {
	LED_GREEN,
	LED_RED,
};

int leds_init(void);

/* One LED: on for on_ms, off for off_ms, flash_count times. A timer runs it, so this returns at once.
 * Replaces any pattern still running. Solid 3 s = (3000, 0, 1). flash_count 0 = both LEDs off
 */
void leds_show(enum led_color color, uint32_t on_ms, uint32_t off_ms, uint8_t flash_count);

/* flash_count for leds_show(): blink until leds_stop_blinking() */
#define LED_FLASH_FOREVER  UINT8_MAX

/* Stop a LED_FLASH_FOREVER blink (LED off). Does nothing if any other pattern is running or done */
void leds_stop_blinking(void);

#endif
