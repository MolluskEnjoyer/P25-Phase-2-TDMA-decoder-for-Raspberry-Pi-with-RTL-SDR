/*
 * bluetooth.h - Bluetooth audio device management for Raspberry Pi
 *
 * Wraps BlueZ bluetoothctl commands to scan, pair, connect, and
 * disconnect Bluetooth A2DP audio sinks from the web interface.
 *
 * Build with BT=1 to enable (requires bluez and bluez-utils).
 */

#ifndef BLUETOOTH_H
#define BLUETOOTH_H

#include <stdbool.h>

/* Maximum tracked devices */
#define BT_MAX_DEVICES  32
#define BT_MAC_LEN      18     /* "XX:XX:XX:XX:XX:XX\0" */
#define BT_NAME_LEN     128

/* Device info */
typedef struct {
    char mac[BT_MAC_LEN];
    char name[BT_NAME_LEN];
    bool paired;
    bool connected;
    bool trusted;
    char icon[32];             /* e.g., "audio-headset", "audio-speakers" */
} bt_device_t;

/* Device list */
typedef struct {
    bt_device_t devices[BT_MAX_DEVICES];
    int count;
} bt_device_list_t;

/* Adapter status */
typedef struct {
    bool available;            /* bluetoothctl found and working */
    bool powered;
    bool discovering;
    char adapter_name[64];
    char adapter_mac[BT_MAC_LEN];
} bt_adapter_status_t;

/* Get adapter status */
int bt_get_status(bt_adapter_status_t *status);

/* Power adapter on/off */
int bt_set_power(bool on);

/* Start/stop discovery scan (blocking for duration_sec if starting) */
int bt_scan(int duration_sec);

/* Cancel an active scan */
int bt_scan_off(void);

/* List known/discovered devices */
int bt_list_devices(bt_device_list_t *list);

/* Pair with a device by MAC address */
int bt_pair(const char *mac);

/* Trust a device (required for auto-reconnect) */
int bt_trust(const char *mac);

/* Connect to a paired device */
int bt_connect(const char *mac);

/* Disconnect from a device */
int bt_disconnect(const char *mac);

/* Remove (unpair) a device */
int bt_remove(const char *mac);

/* Get current system volume (0-100), returns -1 on failure */
int bt_get_volume(int *volume);

/* Set system volume (0-100) */
int bt_set_volume(int volume);

/* Play a short test tone through the default audio output */
int bt_test_audio(void);

#endif /* BLUETOOTH_H */
