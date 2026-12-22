/*
 * Bluetooth: start the stack, set the TX power, build our advertisement and advertise for
 * DL002_ADV_DURATION_MS at a time.
 */

#include <zephyr/logging/log.h>
#include <stdint.h>
#include <errno.h>                  /* ENOENT */
#include <stdlib.h>                 /* abs() */
#include <zephyr/kernel.h>          /* k_work_schedule() */
#include <zephyr/sys/byteorder.h>   /* sys_put_be16(), sys_put_le16() */
#include <zephyr/sys/util.h>        /* MIN(), DIV_ROUND_CLOSEST() */
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/conn.h>  /* BT_CONN_CB_DEFINE(), bt_conn_get_dst() */
#include "app_config.h"             /* DL002_ADV_* settings */
#include "ble.h"
#include "battery.h"                /* BATTERY_NO_READING */
#include "temperature.h"            /* TEMP_NO_READING */
#include "leds.h"                   /* leds_show() */

LOG_MODULE_REGISTER(ble);

/* Advertisement, 31 bytes (the BLE legacy maximum), as seen in nRF Connect raw data:
 * 02 01 04           flags
 * 1B FF              manufacturer data: length 27, type FF; the 26 bytes below follow
 * F7 0E              company 0x0EF7 "Trackonomy Systems, Inc." (little-endian, set by the Bluetooth spec)
 * 52 58              Trackonomy marker (same as AL300)
 * 01                 packet version: bump when this layout changes
 * D4 4A 85 BF 3E 17  MAC, same order as the boot log
 * 09 24              temperature, int16 big-endian, 0.01 °C (0x0924 = 23.40 °C), 80 00 = no reading
 * 80 00              min temperature, reserved (80 00 = no value)
 * 80 00              max temperature, reserved (80 00 = no value)
 * 00 00 00 00        reserved
 * 00 2D              counter, +1 every minute since wake-up, big-endian
 * FF BB              packet ID (constant)
 * 1E                 battery, 0.1 V (0x1E = 3.0 V), FF = no reading. Always the last byte
 */
#define TRACKONOMY_COMPANY_ID  0x0EF7
#define TRACKONOMY_MARKER      0x5258
#define PACKET_VERSION         0x01
#define PACKET_ID              0xFFBB
#define MFG_RESERVED_LEN       4

#define MFG_COMPANY_OFFSET    0
#define MFG_MARKER_OFFSET     (MFG_COMPANY_OFFSET + sizeof(uint16_t))
#define MFG_VERSION_OFFSET    (MFG_MARKER_OFFSET + sizeof(uint16_t))
#define MFG_MAC_OFFSET        (MFG_VERSION_OFFSET + sizeof(uint8_t))
#define MFG_TEMP_OFFSET       (MFG_MAC_OFFSET + BT_ADDR_SIZE)
#define MFG_MIN_TEMP_OFFSET   (MFG_TEMP_OFFSET + sizeof(int16_t))
#define MFG_MAX_TEMP_OFFSET   (MFG_MIN_TEMP_OFFSET + sizeof(int16_t))
#define MFG_RESERVED_OFFSET   (MFG_MAX_TEMP_OFFSET + sizeof(int16_t))
#define MFG_COUNTER_OFFSET    (MFG_RESERVED_OFFSET + MFG_RESERVED_LEN)
#define MFG_PACKET_ID_OFFSET  (MFG_COUNTER_OFFSET + sizeof(uint16_t))
#define MFG_BATTERY_OFFSET    (MFG_PACKET_ID_OFFSET + sizeof(uint16_t))
#define MFG_DATA_LEN          (MFG_BATTERY_OFFSET + sizeof(uint8_t))

/* Every advertising field starts with a length byte and a type byte */
#define AD_FIELD_HEADER_LEN   2
#define AD_FLAGS_LEN          (AD_FIELD_HEADER_LEN + sizeof(uint8_t))
#define AD_MFG_LEN            (AD_FIELD_HEADER_LEN + MFG_DATA_LEN)

BUILD_ASSERT(AD_FLAGS_LEN + AD_MFG_LEN == BT_GAP_ADV_MAX_ADV_DATA_LEN,
             "advertisement must fill the 31-byte BLE legacy maximum");

#define MV_PER_DECIVOLT          100   /* battery byte is in 0.1 V steps */
#define BATTERY_BYTE_MAX         127   /* top bit stays 0, like the old tape's 8-bit battery type */
#define BATTERY_BYTE_NO_READING  0xFF  /* real readings are capped at 127, so FF can only mean this */

/* BG22 datasheet table 4.13 note 3: specified up to 6 dBm; above that, harmonics may exceed
 * regulatory limits. The Silabs library itself allows up to 8.5 dBm, so we limit it here.
 */
#define TX_POWER_MAX_DBM  6
#define DECI_DBM_PER_DBM  10      /* the Silabs library counts power in 0.1 dBm steps */

/* In the Silabs Bluetooth library, but not in any header: Zephyr's driver declares it the
 * same way (zephyr/drivers/bluetooth/hci/hci_silabs_efr32.c). Returns the power actually set.
 */
int16_t BTLE_LL_SetMaxPower(int16_t power);

/* The packet. ble_init() sets its starting state; ble_set_temperature(), ble_set_battery() and
 * ble_set_counter() put in new values. Reserved bytes and the counter start at 00 (static array).
 */
static uint8_t mfg_data[MFG_DATA_LEN];

static const struct bt_data ad[] = {
	BT_DATA_BYTES(BT_DATA_FLAGS, BT_LE_AD_NO_BREDR),
	BT_DATA(BT_DATA_MANUFACTURER_DATA, mfg_data, sizeof(mfg_data)),
};

/* Connectable window: "general discoverable" tells phones they may list us and connect */
static const struct bt_data ad_connectable[] = {
	BT_DATA_BYTES(BT_DATA_FLAGS, BT_LE_AD_GENERAL | BT_LE_AD_NO_BREDR),
	BT_DATA(BT_DATA_MANUFACTURER_DATA, mfg_data, sizeof(mfg_data)),
};

/* Scan response, sent only when a phone asks: our name (CONFIG_BT_DEVICE_NAME), so the phone lists us */
static const struct bt_data sd_connectable[] = {
	BT_DATA(BT_DATA_NAME_COMPLETE, CONFIG_BT_DEVICE_NAME, sizeof(CONFIG_BT_DEVICE_NAME) - 1),
};

/* Stop advertising (does nothing if we aren't advertising) */
void ble_adv_stop(void)
{
	int err = bt_le_adv_stop();

	if (err) {
		LOG_ERR("Advertising failed to stop (err %d)", err);
	}
}

/* Runs DL002_ADV_DURATION_MS after advertising starts (same idea as AL300's stop_adv_wk): radio off */
static void stop_adv_handler(struct k_work *work)
{
	ARG_UNUSED(work);
	ble_adv_stop();
}

static K_WORK_DELAYABLE_DEFINE(stop_adv_work, stop_adv_handler);

/* Runs DL002_CONNECTION_MAX_MS after a phone connects, if it is still connected: drop it (saves battery) */
static void connection_timeout_handler(struct k_work *work)
{
	ARG_UNUSED(work);
	LOG_INF("Phone connected for %d ms: disconnecting", DL002_CONNECTION_MAX_MS);
	ble_disconnect();
}

static K_WORK_DELAYABLE_DEFINE(connection_timeout_work, connection_timeout_handler);

/* Called by the Bluetooth stack when a phone connects (or the attempt fails) */
static void connected(struct bt_conn *conn, uint8_t err)
{
	char address_text[BT_ADDR_LE_STR_LEN];

	bt_addr_le_to_str(bt_conn_get_dst(conn), address_text, sizeof(address_text));
	if (err) {
		LOG_ERR("Connection from %s failed (err 0x%02x)", address_text, err);
		return;
	}
	LOG_INF("Connected: %s", address_text);
	leds_show(LED_GREEN, DL002_LED_CONNECT_ON_MS, DL002_LED_CONNECT_OFF_MS, DL002_LED_CONNECT_FLASHES);
	k_work_schedule(&connection_timeout_work, K_MSEC(DL002_CONNECTION_MAX_MS));
}

/* Called when the connection ends; reason 0x13 = the phone disconnected */
static void disconnected(struct bt_conn *conn, uint8_t reason)
{
	char address_text[BT_ADDR_LE_STR_LEN];

	bt_addr_le_to_str(bt_conn_get_dst(conn), address_text, sizeof(address_text));
	LOG_INF("Disconnected: %s (reason 0x%02x)", address_text, reason);
	k_work_cancel_delayable(&connection_timeout_work);
}

BT_CONN_CB_DEFINE(conn_callbacks) = {
	.connected = connected,
	.disconnected = disconnected,
};

/* For ble_disconnect(): drop this connection. -ENOTCONN = it's already gone */
static void disconnect_conn(struct bt_conn *conn, void *user_data)
{
	ARG_UNUSED(user_data);

	int err = bt_conn_disconnect(conn, BT_HCI_ERR_REMOTE_USER_TERM_CONN);

	if (err && err != -ENOTCONN) {
		LOG_ERR("Disconnect FAILED (err %d)", err);
	}
}

/* Drop the phone, if one is still connected (before sleeping, so the radio stays off) */
void ble_disconnect(void)
{
	bt_conn_foreach(BT_CONN_TYPE_LE, disconnect_conn, NULL);
}

/* Set the Bluetooth TX power (at most TX_POWER_MAX_DBM). The radio uses the nearest step at or
 * just below the request (lowest step -27.5 dBm); the Silabs library returns that step, so we
 * print it. Call after bt_enable().
 */
static void ble_set_tx_power(int8_t requested_dbm)
{
	int8_t allowed_dbm = MIN(requested_dbm, TX_POWER_MAX_DBM);

	if (allowed_dbm != requested_dbm) {
		LOG_WRN("TX power %d dBm is above the %d dBm limit, using %d dBm",
		        requested_dbm, TX_POWER_MAX_DBM, allowed_dbm);
	}

	int16_t set_deci_dbm = BTLE_LL_SetMaxPower(allowed_dbm * DECI_DBM_PER_DBM);
	int set_deci_dbm_abs = abs(set_deci_dbm);

	/* Whole numbers, no %f: -275 -> "-27.5" */
	LOG_INF("TX power: requested %d dBm, radio uses %s%d.%d dBm",
	        allowed_dbm, (set_deci_dbm < 0) ? "-" : "",
	        set_deci_dbm_abs / DECI_DBM_PER_DBM, set_deci_dbm_abs % DECI_DBM_PER_DBM);
}

/* Start the Bluetooth stack, set the TX power and the packet's starting state.
 * Returns 0, the bt_enable() error, or -ENOENT if there is no address.
 */
int ble_init(void)
{
	/* Start the Bluetooth stack (radio library, controller) */
	int err = bt_enable(NULL);

	if (err) {
		LOG_ERR("Bluetooth init failed (err %d)", err);
		return err;
	}
	LOG_INF("Bluetooth initialized");

	ble_set_tx_power(DL002_ADV_TX_POWER_DBM);   /* prints the power the radio actually uses */

	/* Our own (identity) address, e.g. D4:4A:85:BF:3E:17 (public) */
	bt_addr_le_t identity_address;
	size_t identity_count = 1;
	char address_text[BT_ADDR_LE_STR_LEN];

	bt_id_get(&identity_address, &identity_count);
	if (identity_count == 0) {
		LOG_ERR("Bluetooth address FAILED: no identity address");
		return -ENOENT;
	}
	bt_addr_le_to_str(&identity_address, address_text, sizeof(address_text));
	LOG_INF("Bluetooth address %s", address_text);

	/* Starting state of the packet. Company ID little-endian (Bluetooth spec), our fields big-endian */
	sys_put_le16(TRACKONOMY_COMPANY_ID, &mfg_data[MFG_COMPANY_OFFSET]);
	sys_put_be16(TRACKONOMY_MARKER, &mfg_data[MFG_MARKER_OFFSET]);
	mfg_data[MFG_VERSION_OFFSET] = PACKET_VERSION;
	sys_put_be16(PACKET_ID, &mfg_data[MFG_PACKET_ID_OFFSET]);

	/* No values yet: "no reading" instead of 0.00 °C / 0 V. Min/max stay like this (reserved) */
	ble_set_temperature(TEMP_NO_READING);
	ble_set_battery(BATTERY_NO_READING);
	sys_put_be16((uint16_t)TEMP_NO_READING, &mfg_data[MFG_MIN_TEMP_OFFSET]);
	sys_put_be16((uint16_t)TEMP_NO_READING, &mfg_data[MFG_MAX_TEMP_OFFSET]);

	/* Copy the MAC into the advertisement. Zephyr stores it reversed, so val[5] goes first
	 * to make it read the same as the boot log.
	 */
	for (int byte_index = 0; byte_index < BT_ADDR_SIZE; byte_index++) {
		mfg_data[MFG_MAC_OFFSET + byte_index] = identity_address.a.val[BT_ADDR_SIZE - 1 - byte_index];
	}
	return 0;
}

/* Put the temperature into the advertisement (big-endian: 2340 -> 09 24).
 * Goes on air from the next ble_adv_start().
 */
void ble_set_temperature(int16_t temp_centi_celsius)
{
	sys_put_be16((uint16_t)temp_centi_celsius, &mfg_data[MFG_TEMP_OFFSET]);
}

/* Put the battery voltage into the advertisement, in 0.1 V steps: 3008 mV -> 30 (0x1E).
 * No reading (BATTERY_NO_READING) -> FF. Goes on air from the next ble_adv_start().
 */
void ble_set_battery(uint16_t battery_mv)
{
	if (battery_mv == BATTERY_NO_READING) {
		mfg_data[MFG_BATTERY_OFFSET] = BATTERY_BYTE_NO_READING;
		return;
	}

	/* Rounded to the nearest 0.1 V (2990 mV -> 30); plain division would always round down (29) */
	uint32_t battery_decivolts = DIV_ROUND_CLOSEST(battery_mv, MV_PER_DECIVOLT);

	/* Capped so it fits the byte without wrapping, and can never be mistaken for FF */
	mfg_data[MFG_BATTERY_OFFSET] = MIN(battery_decivolts, BATTERY_BYTE_MAX);
}

/* Put the counter into the advertisement (big-endian: 45 -> 00 2D).
 * Goes on air from the next ble_adv_start().
 */
void ble_set_counter(uint16_t minutes_since_wake)
{
	sys_put_be16(minutes_since_wake, &mfg_data[MFG_COUNTER_OFFSET]);
}

/* Start advertising: non-connectable, fixed identity address, one packet every
 * DL002_ADV_INTERVAL_MS. An alarm stops it after DL002_ADV_DURATION_MS.
 * Returns 0, or the bt_le_adv_start() error.
 */
int ble_adv_start(void)
{
	int err = bt_le_adv_start(BT_LE_ADV_PARAM(BT_LE_ADV_OPT_USE_IDENTITY,
						  BT_GAP_MS_TO_ADV_INTERVAL(DL002_ADV_INTERVAL_MS),
						  BT_GAP_MS_TO_ADV_INTERVAL(DL002_ADV_INTERVAL_MS), NULL),
				  ad, ARRAY_SIZE(ad), NULL, 0);

	if (err) {
		LOG_ERR("Advertising failed to start (err %d)", err);
		return err;
	}

	/* Alarm: stop advertising after DL002_ADV_DURATION_MS */
	k_work_schedule(&stop_adv_work, K_MSEC(DL002_ADV_DURATION_MS));
	return 0;
}

/* Start connectable advertising (one packet every DL002_CONNECTABLE_ADV_INTERVAL_MS).
 * Runs until ble_adv_stop(), or until a phone connects (then the stack stops it).
 * Returns 0, or the bt_le_adv_start() error.
 */
int ble_adv_start_connectable(void)
{
	int err = bt_le_adv_start(BT_LE_ADV_PARAM(BT_LE_ADV_OPT_CONN | BT_LE_ADV_OPT_USE_IDENTITY,
						  BT_GAP_MS_TO_ADV_INTERVAL(DL002_CONNECTABLE_ADV_INTERVAL_MS),
						  BT_GAP_MS_TO_ADV_INTERVAL(DL002_CONNECTABLE_ADV_INTERVAL_MS), NULL),
				  ad_connectable, ARRAY_SIZE(ad_connectable),
				  sd_connectable, ARRAY_SIZE(sd_connectable));

	if (err) {
		LOG_ERR("Connectable advertising failed to start (err %d)", err);
		return err;
	}
	LOG_INF("Connectable for %d ms", DL002_CONNECTABLE_WINDOW_MS);
	return 0;
}
