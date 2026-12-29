/*
 * Factory calibration over UART, driven by MOKO's PC test tool
 * (MOKO "PT100 Two-Point Calibration Procedure").
 * At power-on the UART listens for a while, then is switched off (clock off, pins off)
 * so the sleep current is the same as without it.
 */
#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/pm/device.h>          /* pm_device_action_run(): UART off */
#include <zephyr/logging/log.h>
#include "calibration_uart.h"

LOG_MODULE_REGISTER(calibration_uart);

/* Listen this long after power-on. Placeholder until MOKO says how long their tool needs */
#define CALIBRATION_UART_LISTEN_MS  10000

static const struct device *const uart = DEVICE_DT_GET(DT_NODELABEL(usart1));

/* Power-on: UART on for CALIBRATION_UART_LISTEN_MS, then off */
void calibration_uart_listen(void)
{
	if (!device_is_ready(uart)) {
		LOG_ERR("Calibration UART not ready");
		return;
	}
	LOG_INF("Calibration UART: listening %d ms", CALIBRATION_UART_LISTEN_MS);
	k_msleep(CALIBRATION_UART_LISTEN_MS);   /* piece 2: answer commands here */

	/* Off: clock off, pins off (usart1_sleep in dl002-pinctrl.dtsi) */
	int err = pm_device_action_run(uart, PM_DEVICE_ACTION_SUSPEND);

	if (err) {
		LOG_ERR("Calibration UART: off FAILED (err %d)", err);
	} else {
		LOG_INF("Calibration UART: off");
	}
}
