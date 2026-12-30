#ifndef TEMPERATURE_H
#define TEMPERATURE_H

#include <stdint.h>

#define TEMP_NO_READING  INT16_MIN   /* 0x8000: no valid reading */

int temperature_init(void);
int16_t temperature_read(void);
/* PT100 resistance in 0.01 ohm, not corrected by the calibration. 0 = no valid reading */
uint16_t temperature_read_ohm_x100(void);

#endif
