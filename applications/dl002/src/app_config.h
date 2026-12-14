#ifndef APP_CONFIG_H
#define APP_CONFIG_H

#include <zephyr/toolchain.h>   /* BUILD_ASSERT() */

/* Each cycle: read the temperature if one is due, start advertising (an alarm stops it after
 * DL002_ADV_DURATION_MS), sleep DL002_ADV_CYCLE_MS
 */
#define DL002_ADV_INTERVAL_MS   20      /* time between packets while advertising (BLE min 20 ms) */
#define DL002_ADV_DURATION_MS   50     /* how long we advertise each cycle */
#define DL002_ADV_CYCLE_MS      250    /* start of one cycle to the start of the next (+ reading time) */
#define DL002_ADV_JITTER_MS     10      /* random 0..10 ms added to each cycle, so tapes don't stay in step */
#define DL002_ADV_TX_POWER_DBM  0       /* radio output power, max +6 dBm (lowest step -27.5) */

BUILD_ASSERT(DL002_ADV_DURATION_MS < DL002_ADV_CYCLE_MS, "advertising must be shorter than the cycle");

/* A new temperature reading at most every DL002_TEMP_MEASURE_INTERVAL_MS, checked once per cycle */
#define DL002_TEMP_MEASURE_INTERVAL_MS  60000   /* 1 min */

/* After power-on a phone can connect for this long (to configure the device later) */
#define DL002_CONNECTABLE_WINDOW_MS       15000   /* 15 s */
#define DL002_CONNECTABLE_ADV_INTERVAL_MS 100     /* one packet every 100 ms during the window */

/* Green LED: on during the connectable window, then one short blink after every reading */
#define DL002_LED_BLINK_MS  50      /* how long each blink is on; try on hardware for visibility */

/* Brand-new tape: sleep until the button is held this long (once activated it remembers) */
#define DL002_BUTTON_HOLD_MS  3000    /* 3 s */
#define DL002_BUTTON_POLL_MS  100     /* while held: how often we check it is still down */

#endif
