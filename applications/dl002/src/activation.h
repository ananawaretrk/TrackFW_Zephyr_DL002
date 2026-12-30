#ifndef ACTIVATION_H
#define ACTIVATION_H

#include <stdbool.h>

/* Activation flag in flash page A (0x7C000): set by holding the button while asleep,
 * cleared by holding it while running or by MOKO's sleep command (0x34, calibration_uart.c)
 */

/* true if this tape was activated before. If the flash can't be read: false (sleeps, safe side) */
bool is_activated(void);

/* Remember the activation: erase page A (it may hold old data), then write the flag */
void save_activated(void);

/* Put to sleep: erase page A, so if the chip ever resets while asleep it stays asleep */
void save_sleeping(void);

#endif
