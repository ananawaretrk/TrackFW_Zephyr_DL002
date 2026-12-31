/*
 * Factory calibration over UART, driven by MOKO's PC test tool
 * (MOKO "PT100 Two-Point Calibration Procedure"; their reference code uart_commd.c).
 * At power-on the UART listens for a while, answers the tool, then is switched off
 * (clock off, pins off) so the sleep current is the same as without it.
 *
 * Frame (doc 2.1): ED | dir | CMD | LEN | DATA (LEN bytes) | CS | EE
 *   dir: 01 = PC -> tag, 02 = tag -> PC. CS = sum of the DATA bytes (low 8 bits).
 *   Result replies: ED 02 CMD 01 AA AA EE (success) or ... 55 55 EE (failure).
 * Polling, no interrupts (smaller code): the CPU checks for bytes in a loop while listening.
 * MOKO's tool waits for each reply before sending again (doc 4.3), so nothing is missed.
 */
#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/uart.h>       /* uart_poll_in(), uart_poll_out() */
#include <zephyr/pm/device.h>          /* pm_device_action_run(): UART off */
#include <zephyr/logging/log.h>
#include <zephyr/sys/byteorder.h>      /* sys_put_be16(), sys_put_be32(), sys_get_be16() */
#include <em_device.h>                 /* DEVINFO: the chip's built-in MAC address */
#include "calibration_uart.h"
#include "activation.h"                /* save_sleeping(), is_activated(): 0x34 */
#include "temperature.h"               /* temperature_read_ohm_x100(): 0x45 */
#include "calibration.h"               /* calibration_get(), _calculate(), _save(): 0x43, 0x44 */

LOG_MODULE_REGISTER(calibration_uart);

/* Listen this long after power-on, and again after each command. MOKO's own firmware keeps
 * its UART open 30 s after power-on (MOKO, 2026-12-30); also covers their 30 s resistor swap (doc 4.5)
 */
#define CALIBRATION_UART_LISTEN_MS  30000
/* Bytes inside a frame come < 1 ms apart (a few ms if the PC's USB adapter splits it).
 * Half a frame and then this long with nothing = junk: throw it away
 */
#define FRAME_GAP_MS  50

#define FRAME_HEAD      0xED
#define FRAME_END       0xEE
#define FROM_PC         0x01
#define TO_PC           0x02
#define FRAME_MAX_DATA  8      /* longest DATA in the doc: 8 bytes (0x44 reply) */
#define FRAME_OVERHEAD  6      /* ED, dir, CMD, LEN, CS, EE */
#define RESULT_SUCCESS  0xAA
#define RESULT_FAILURE  0x55

/* Commands (doc 2.2) */
#define COMMAND_MAC         0x01
#define COMMAND_RESISTANCE  0x45
#define COMMAND_CALIBRATION_READ  0x44
#define COMMAND_SLEEP       0x34
#define COMMAND_CALIBRATE_R0  0x42
#define COMMAND_CALIBRATE_RH  0x43

/* Calibration (doc 4.3-4.5; MOKO PT100_Calibration.h) */
#define CALIBRATION_START         0x01    /* 0x42/0x43 DATA[0] (frame byte 4) = "Start calibration" (doc 4.3) */
#define CALIBRATION_SAMPLES       4       /* reads averaged (GAIN_SAMPLE_TIMES) */
#define CALIBRATION_RH_WINDOW_MS  30000   /* 0x43 allowed this long after the 0x42 reply (GAINRH_SAMPLE_WAIT_S) */

/* MOKO's firmware ignores the same command again within 300 ms (uart_commd.c:79-97),
 * so a repeated command gets one reply, not two
 */
#define REPEAT_IGNORE_MS  300

static const struct device *const uart = DEVICE_DT_GET(DT_NODELABEL(usart1));

/* 0x42 results, kept in RAM only (0x43 uses them) */
static uint16_t r0_nominal_x100;   /* what the resistor should be (100.00 ohm), 0.01 ohm */
static uint32_t r0_average_x100;   /* what we measured on it, 0.01 ohm */
static int64_t rh_window_end;      /* 0x43 allowed until this time. 0 = no good 0x42 yet */

/* A frame from the PC, ending in EE, with the right checksum */
static bool frame_is_valid(const uint8_t *frame)
{
	uint8_t data_length = frame[3];
	uint8_t checksum = 0;

	for (int index = 0; index < data_length; index++) {
		checksum += frame[4 + index];
	}
	return (frame[1] == FROM_PC) && (frame[4 + data_length] == checksum) &&
	       (frame[5 + data_length] == FRAME_END);
}

/* Send ED 02 CMD LEN DATA CS EE */
static void send_reply(uint8_t command, const uint8_t *data, uint8_t data_length)
{
	uint8_t checksum = 0;

	uart_poll_out(uart, FRAME_HEAD);
	uart_poll_out(uart, TO_PC);
	uart_poll_out(uart, command);
	uart_poll_out(uart, data_length);
	for (int index = 0; index < data_length; index++) {
		uart_poll_out(uart, data[index]);
		checksum += data[index];
	}
	uart_poll_out(uart, checksum);
	uart_poll_out(uart, FRAME_END);
}

/* Send ED 02 CMD 01 AA AA EE (success) or ED 02 CMD 01 55 55 EE (failure) */
static void send_result(uint8_t command, bool success)
{
	uint8_t result = success ? RESULT_SUCCESS : RESULT_FAILURE;

	send_reply(command, &result, 1);
}

/* 0x01 reply: the chip's built-in MAC (DEVINFO EUI48, checked on 3E:17 = our Bluetooth address),
 * in display order: D4 4A 85 BF 3E 17
 */
static void send_mac(void)
{
	uint8_t mac[6];

	sys_put_be16((uint16_t)DEVINFO->EUI48H, &mac[0]);   /* D4 4A */
	sys_put_be32(DEVINFO->EUI48L, &mac[2]);               /* 85 BF 3E 17 */
	send_reply(COMMAND_MAC, mac, sizeof(mac));
}

/* 0x45 reply: PT100 resistance in 0.01 ohm, 2 bytes big-endian, not corrected by the
 * calibration (doc 4.2: 100.00 ohm -> 27 10). 0 = no valid reading, as MOKO's firmware
 */
static void send_resistance(void)
{
	uint8_t resistance[2];

	sys_put_be16(temperature_read_ohm_x100(), resistance);
	send_reply(COMMAND_RESISTANCE, resistance, sizeof(resistance));
}

/* 0x44 reply: gain then offset in use now, 4 bytes each, signed big-endian (doc 4.6) */
static void send_calibration(void)
{
	int32_t gain_q16;
	int32_t offset_x100;
	uint8_t values[8];

	calibration_get(&gain_q16, &offset_x100);
	sys_put_be32((uint32_t)gain_q16, &values[0]);
	sys_put_be32((uint32_t)offset_x100, &values[4]);
	send_reply(COMMAND_CALIBRATION_READ, values, sizeof(values));
}

/* 4 resistance reads averaged, in 0.01 ohm (as MOKO's Task_PT100_calibration).
 * false if any read fails: a failed read is not averaged in (doc 4.3: 55 -> check resistor, wiring)
 */
static bool read_average_ohm_x100(uint32_t *average_x100)
{
	uint32_t sum = 0;

	for (int sample = 0; sample < CALIBRATION_SAMPLES; sample++) {
		uint16_t reading_x100 = temperature_read_ohm_x100();

		if (reading_x100 == 0) {
			return false;
		}
		sum += reading_x100;
	}
	*average_x100 = sum / CALIBRATION_SAMPLES;
	LOG_INF("Calibration: average R = %u (0.01 ohm)", *average_x100);
	return true;
}

/* 0x42: measure the 100 ohm resistor (doc 4.3). DATA: 01, then what it should be (0.01 ohm, big-endian).
 * true = done, 0x43 allowed for 30 s. false = bad command or a read failed
 */
static bool calibrate_r0(const uint8_t *data, uint8_t data_length)
{
	if (data_length != 3 || data[0] != CALIBRATION_START) {
		return false;
	}
	rh_window_end = 0;   /* a new 0x42 starts over */
	if (!read_average_ohm_x100(&r0_average_x100)) {
		return false;
	}
	r0_nominal_x100 = sys_get_be16(&data[1]);
	rh_window_end = k_uptime_get() + CALIBRATION_RH_WINDOW_MS;   /* starts after the reads (doc 4.5) */
	return true;
}

/* 0x43: measure the 180 ohm resistor, work out gain/offset, save (doc 4.4).
 * Only within 30 s of a good 0x42, one try (doc 4.5). true only once saved and read back
 */
static bool calibrate_rh(const uint8_t *data, uint8_t data_length)
{
	uint32_t rh_average_x100;
	int32_t gain_q16;
	int32_t offset_x100;
	bool window_open = (rh_window_end != 0) && (k_uptime_get() < rh_window_end);

	if (data_length != 3 || data[0] != CALIBRATION_START || !window_open) {
		return false;
	}
	rh_window_end = 0;   /* one try: any failure -> start again from 0x42 (doc 4.5) */
	if (!read_average_ohm_x100(&rh_average_x100)) {
		return false;
	}
	if (!calibration_calculate(r0_nominal_x100, sys_get_be16(&data[1]),
				   r0_average_x100, rh_average_x100, &gain_q16, &offset_x100)) {
		return false;
	}
	return calibration_save(gain_q16, offset_x100) == 0;
}

/* Answer one command. Returns true once 0x34 (sleep) is done: stop listening */
static bool answer_command(uint8_t command, const uint8_t *data, uint8_t data_length)
{
	switch (command) {
	case COMMAND_MAC:
		/* Read only (LEN 0). Writing a MAC (LEN 6) is refused: the MAC is the chip's own */
		if (data_length == 0) {
			send_mac();
		} else {
			send_result(command, false);
		}
		return false;
	case COMMAND_RESISTANCE:
		/* Read only (LEN 0), as MOKO's firmware */
		if (data_length == 0) {
			send_resistance();
		} else {
			send_result(command, false);
		}
		return false;
	case COMMAND_CALIBRATION_READ:
		/* Read only (LEN 0): the host never writes them (doc 4.6) */
		if (data_length == 0) {
			send_calibration();
		} else {
			send_result(command, false);
		}
		return false;
	case COMMAND_CALIBRATE_R0:
		send_result(command, calibrate_r0(data, data_length));
		return false;
	case COMMAND_CALIBRATE_RH:
		send_result(command, calibrate_rh(data, data_length));
		return false;
	case COMMAND_SLEEP:
		/* Say "success" only once it will surely sleep: "asleep" saved in flash and read back */
		save_sleeping();
		if (is_activated()) {
			send_result(command, false);   /* 55: MOKO's tool sends 0x34 again (doc step 6) */
			return false;                  /* keep listening for it */
		}
		send_result(command, true);
		return true;
	default:
		return false;   /* unknown command: no reply, as in MOKO's firmware */
	}
}

/* Power-on: answer commands until CALIBRATION_UART_LISTEN_MS passes without one, or until 0x34
 * is done, then UART off
 */
void calibration_uart_listen(void)
{
	uint8_t frame[FRAME_OVERHEAD + FRAME_MAX_DATA];
	size_t frame_length = 0;
	uint8_t received_byte;
	int64_t last_byte_time = 0;
	uint8_t last_command = 0;
	int64_t last_command_time = 0;
	bool sleep_done = false;

	if (!device_is_ready(uart)) {
		LOG_ERR("Calibration UART not ready");
		return;
	}
	LOG_INF("Calibration UART: listening %d ms", CALIBRATION_UART_LISTEN_MS);
	int64_t listen_until = k_uptime_get() + CALIBRATION_UART_LISTEN_MS;

	while (!sleep_done && k_uptime_get() < listen_until) {
		/* Byte waiting? No: drop a half frame after FRAME_GAP_MS of nothing */
		if (uart_poll_in(uart, &received_byte) != 0) {
			if (frame_length > 0 && k_uptime_get() - last_byte_time > FRAME_GAP_MS) {
				frame_length = 0;
			}
			continue;
		}
		last_byte_time = k_uptime_get();

		/* Add it to the frame: ignore everything until ED */
		if (frame_length == 0 && received_byte != FRAME_HEAD) {
			continue;
		}
		frame[frame_length++] = received_byte;

		/* Whole frame in? (LEN + 6 bytes) */
		if (frame_length < 4) {
			continue;                                   /* LEN not in yet */
		}
		if (frame[3] > FRAME_MAX_DATA) {
			frame_length = 0;                           /* too long: not a frame of ours */
			continue;
		}
		if (frame_length < FRAME_OVERHEAD + frame[3]) {
			continue;                                   /* rest not in yet */
		}

		/* Real and not a quick repeat? Answer, restart the timer, remember it */
		uint8_t command = frame[2];
		int64_t now = k_uptime_get();
		bool repeat = (command == last_command) && (now - last_command_time < REPEAT_IGNORE_MS);

		if (frame_is_valid(frame) && !repeat) {
			LOG_INF("Calibration UART: command 0x%02x", command);
			sleep_done = answer_command(command, &frame[4], frame[3]);
			listen_until = k_uptime_get() + CALIBRATION_UART_LISTEN_MS;
			last_command = command;
			last_command_time = now;
		}

		/* Start fresh: empty the frame and anything left over */
		frame_length = 0;
		while (uart_poll_in(uart, &received_byte) == 0) {
		}
	}

	/* Off: clock off, pins off (usart1_sleep in dl002-pinctrl.dtsi).
	 * uart_poll_out() already waited until the last reply byte left the wire
	 */
	int err = pm_device_action_run(uart, PM_DEVICE_ACTION_SUSPEND);

	if (err) {
		LOG_ERR("Calibration UART: off FAILED (err %d)", err);
	} else {
		LOG_INF("Calibration UART: off");
	}
}
