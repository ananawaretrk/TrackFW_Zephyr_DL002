#ifndef CALIBRATION_UART_H
#define CALIBRATION_UART_H

/* Power-on: listen for MOKO's PC tool on the UART for a while, then switch the UART off */
void calibration_uart_listen(void);

#endif
