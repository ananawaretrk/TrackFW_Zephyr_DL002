#ifndef APP_CONFIG_H
#define APP_CONFIG_H

#include <zephyr/toolchain.h>   /* BUILD_ASSERT() */

/* Each cycle: read the temperature if one is due, start advertising (an alarm stops it after
 * DL002_ADV_DURATION_MS), sleep DL002_ADV_CYCLE_MS +/- DL002_ADV_JITTER_MS
 */
#define DL002_ADV_INTERVAL_MS   20      /* time between packets while advertising (BLE min 20 ms) */
#define DL002_ADV_DURATION_MS   50     /* how long we advertise each cycle */
#define DL002_ADV_CYCLE_MS      1000    /* average start of one cycle to the start of the next (+ reading time) */
#define DL002_ADV_JITTER_MS     200      /* random -200..+200 ms on each cycle (800..1200 ms), so tapes don't stay in step */
#define DL002_ADV_TX_POWER_DBM  0       /* radio output power, max +6 dBm (lowest step -27.5) */

BUILD_ASSERT(DL002_ADV_DURATION_MS < DL002_ADV_CYCLE_MS - DL002_ADV_JITTER_MS, "advertising must be shorter than the cycle");

/* A new temperature reading at most every DL002_TEMP_MEASURE_INTERVAL_MS, checked once per cycle */
#define DL002_TEMP_MEASURE_INTERVAL_MS  60000   /* 1 min */

/* After waking a phone can connect for this long (to configure the device later) */
#define DL002_CONNECTABLE_WINDOW_MS       15000   /* 15 s */
#define DL002_CONNECTABLE_ADV_INTERVAL_MS 100     /* one packet every 100 ms during the window */
#define DL002_CONNECTION_MAX_MS           180000  /* phone dropped 3 min after connecting or after its last DFU command */

/* Hold the button this long to wake up or to go to sleep (REQ-025, REQ-026) */
#define DL002_BUTTON_HOLD_MS  3000    /* 3 s */
#define DL002_BUTTON_POLL_MS  100     /* while held: how often we check it is still down */
#define DL002_BUTTON_DEBOUNCE_MS  30  /* contacts bounce for a few ms: a press counts only if still down after this */

/* Single click while running: green LED solid this long (REQ-028) */
#define DL002_LED_CLICK_MS  5000      /* 5 s */

/* Button held while running: red LED solid this long, then asleep (REQ-026) */
#define DL002_LED_SLEEP_MS  3000      /* 3 s */

/* Woken by the button: green flashes once a second, 3 times (REQ-025). On time kept short to save power */
#define DL002_LED_WAKE_ON_MS    100
#define DL002_LED_WAKE_OFF_MS   900
#define DL002_LED_WAKE_FLASHES  3

/* Phone connected: green blinks twice (REQ-027). Kept short to save power */
#define DL002_LED_CONNECT_ON_MS    100
#define DL002_LED_CONNECT_OFF_MS   150
#define DL002_LED_CONNECT_FLASHES  2

/* DFU upload: green blinks until the whole image is in, then red solid 3 s and the restart (REQ-029).
 * 0.1 s in every 1 s: easy to see, the LED is on only 10 % of the time
 */
#define DL002_LED_DFU_ON_MS    100
#define DL002_LED_DFU_OFF_MS   900
#define DL002_LED_DFU_DONE_MS  3000

#endif
