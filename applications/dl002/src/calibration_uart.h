#ifndef CALIBRATION_UART_H
#define CALIBRATION_UART_H

/* Power-on: answer MOKO's PC tool on the UART for a while, then switch the UART off.
 * Its sleep command (0x34) gets "success" only once "asleep" is saved in flash and read back
 */
void calibration_uart_listen(void);

#endif
