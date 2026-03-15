/*
 * bluetooth.c - Bluetooth audio device management via BlueZ
 *
 * Shells out to bluetoothctl to manage Bluetooth devices.
 * Designed for Raspberry Pi CM4 with built-in Bluetooth.
 *
 * Compile with -DUSE_BT to enable.
 * Requires: bluez installed on the Pi.
 */

#include "bluetooth.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <ctype.h>
#include <unistd.h>
#include <stdarg.h>
#include <time.h>

#ifdef USE_BT

/* Diagnostic log helper — timestamped lines prefixed with DIAG:BT */
static void bt_diag(const char *fmt, ...)
{
    struct timespec ts;
    clock_gettime(CLOCK_REALTIME, &ts);
    struct tm tm;
    localtime_r(&ts.tv_sec, &tm);
    fprintf(stderr, "DIAG:BT [%02d:%02d:%02d.%03ld] ",
            tm.tm_hour, tm.tm_min, tm.tm_sec, ts.tv_nsec / 1000000);
    va_list ap;
    va_start(ap, fmt);
    vfprintf(stderr, fmt, ap);
    va_end(ap);
    fprintf(stderr, "\n");
    fflush(stderr);

    /* Also to stdout for webserver log_reader */
    printf("DIAG:BT [%02d:%02d:%02d.%03ld] ",
           tm.tm_hour, tm.tm_min, tm.tm_sec, ts.tv_nsec / 1000000);
    va_list ap2;
    va_start(ap2, fmt);
    vprintf(fmt, ap2);
    va_end(ap2);
    printf("\n");
    fflush(stdout);
}

/* Validate MAC address format XX:XX:XX:XX:XX:XX */
static bool valid_mac(const char *mac)
{
    if (!mac || strlen(mac) != 17) return false;
    for (int i = 0; i < 17; i++) {
        if (i % 3 == 2) {
            if (mac[i] != ':') return false;
        } else {
            if (!isxdigit((unsigned char)mac[i])) return false;
        }
    }
    return true;
}

/* Strip ANSI escape sequences from a buffer in-place */
static void strip_ansi(char *buf)
{
    char *r = buf, *w = buf;
    while (*r) {
        if (*r == '\033') {
            r++;
            if (*r == '[') {
                r++;
                while (*r && !isalpha((unsigned char)*r)) r++;
                if (*r) r++; /* skip the final letter */
            }
            continue;
        }
        *w++ = *r++;
    }
    *w = '\0';
}

/* Run a bluetoothctl command and capture output.
 * Returns 0 on success, -1 on failure. Output stored in buf. */
static int btctl_run(const char *subcmd, char *buf, size_t buf_sz)
{
    char cmd[512];
    snprintf(cmd, sizeof(cmd), "bluetoothctl %s 2>&1", subcmd);
    bt_diag("exec: %s", cmd);

    FILE *fp = popen(cmd, "r");
    if (!fp) { bt_diag("FAIL: popen() returned NULL"); buf[0] = '\0'; return -1; }

    size_t total = 0;
    char line[256];
    while (fgets(line, sizeof(line), fp) && total < buf_sz - 1) {
        size_t len = strlen(line);
        if (total + len < buf_sz - 1) {
            memcpy(buf + total, line, len);
            total += len;
        }
    }
    buf[total] = '\0';
    pclose(fp);

    strip_ansi(buf);
    bt_diag("result: %zu bytes captured", total);
    return 0;
}

/* Run a simple bluetoothctl command, don't need output */
static int btctl_exec(const char *subcmd)
{
    char buf[2048];
    return btctl_run(subcmd, buf, sizeof(buf));
}

/*
 * Run a multi-line interactive bluetoothctl session by piping commands
 * through stdin with the NoInputNoOutput agent set via CLI flag.
 * 'commands' is a newline-separated list of commands to send.
 * 'wait_sec' is how long to keep the session alive for the operation to complete.
 * Returns the captured output in buf.
 */
static int btctl_interactive(const char *commands, int wait_sec, char *buf, size_t buf_sz)
{
    /* Use --agent NoInputNoOutput as a CLI flag (not an interactive command)
     * and keep the pipe open with sleep so bluetoothctl stays alive during
     * the BT handshake. Then send quit to exit cleanly. */
    char cmd[1024];
    snprintf(cmd, sizeof(cmd),
             "{ echo -e '%s'; sleep %d; echo quit; } | "
             "bluetoothctl --agent NoInputNoOutput 2>&1",
             commands, wait_sec);

    FILE *fp = popen(cmd, "r");
    if (!fp) { buf[0] = '\0'; return -1; }

    size_t total = 0;
    char line[256];
    while (fgets(line, sizeof(line), fp) && total < buf_sz - 1) {
        size_t len = strlen(line);
        if (total + len < buf_sz - 1) {
            memcpy(buf + total, line, len);
            total += len;
        }
    }
    buf[total] = '\0';
    pclose(fp);
    strip_ansi(buf);
    return 0;
}

int bt_get_status(bt_adapter_status_t *status)
{
    memset(status, 0, sizeof(*status));

    char buf[4096];
    if (btctl_run("show", buf, sizeof(buf)) != 0 || strstr(buf, "Controller") == NULL) {
        /* bluetoothctl not available or no adapter */
        return -1;
    }

    status->available = true;

    /* Parse "Controller XX:XX:XX:XX:XX:XX ..." */
    const char *p = strstr(buf, "Controller ");
    if (p) {
        p += 11; /* skip "Controller " */
        if (strlen(p) >= 17) {
            strncpy(status->adapter_mac, p, 17);
            status->adapter_mac[17] = '\0';
        }
    }

    /* Parse "Name: ..." */
    p = strstr(buf, "Name: ");
    if (p) {
        p += 6;
        int i = 0;
        while (*p && *p != '\n' && *p != '\r' && i < (int)sizeof(status->adapter_name) - 1)
            status->adapter_name[i++] = *p++;
        status->adapter_name[i] = '\0';
    }

    /* Parse "Powered: yes/no" */
    p = strstr(buf, "Powered: ");
    if (p) {
        p += 9;
        status->powered = (*p == 'y' || *p == 'Y');
    }

    /* Parse "Discovering: yes/no" */
    p = strstr(buf, "Discovering: ");
    if (p) {
        p += 13;
        status->discovering = (*p == 'y' || *p == 'Y');
    }

    return 0;
}

int bt_set_power(bool on)
{
    return btctl_exec(on ? "power on" : "power off");
}

int bt_scan(int duration_sec)
{
    if (duration_sec < 1) duration_sec = 5;
    if (duration_sec > 30) duration_sec = 30;
    bt_diag("Starting BT scan for %d seconds", duration_sec);

    /* Use bluetoothctl --timeout which properly handles non-interactive scan.
     * This blocks for the duration then exits cleanly. */
    char cmd[256];
    snprintf(cmd, sizeof(cmd), "--timeout %d scan on", duration_sec);

    char buf[8192];
    btctl_run(cmd, buf, sizeof(buf));
    bt_diag("Scan complete");
    return 0;
}

int bt_scan_off(void)
{
    return btctl_exec("scan off");
}

int bt_list_devices(bt_device_list_t *list)
{
    memset(list, 0, sizeof(*list));

    char buf[8192];
    if (btctl_run("devices", buf, sizeof(buf)) != 0)
        return -1;

    /* Parse lines like "Device XX:XX:XX:XX:XX:XX DeviceName" */
    char *line = strtok(buf, "\n");
    while (line && list->count < BT_MAX_DEVICES) {
        const char *dp = strstr(line, "Device ");
        if (dp) {
            dp += 7; /* skip "Device " */
            if (strlen(dp) >= 17 && dp[2] == ':' && dp[5] == ':') {
                bt_device_t *dev = &list->devices[list->count];
                strncpy(dev->mac, dp, 17);
                dev->mac[17] = '\0';

                /* Name follows after MAC + space */
                const char *name_start = dp + 18;
                if (*name_start) {
                    /* Strip ANSI escape codes and control chars */
                    int j = 0;
                    const char *ns = name_start;
                    while (*ns && j < BT_NAME_LEN - 1) {
                        if (*ns == '\033') {
                            /* Skip ANSI sequence */
                            while (*ns && *ns != 'm') ns++;
                            if (*ns) ns++;
                            continue;
                        }
                        if (*ns >= 32)
                            dev->name[j++] = *ns;
                        ns++;
                    }
                    dev->name[j] = '\0';
                    /* Trim trailing whitespace */
                    while (j > 0 && dev->name[j - 1] == ' ')
                        dev->name[--j] = '\0';
                }
                if (dev->name[0] == '\0')
                    strncpy(dev->name, dev->mac, BT_NAME_LEN - 1);

                list->count++;
            }
        }
        line = strtok(NULL, "\n");
    }

    /* Now get detailed info for each device */
    for (int i = 0; i < list->count; i++) {
        bt_device_t *dev = &list->devices[i];
        char info_cmd[64];
        snprintf(info_cmd, sizeof(info_cmd), "info %s", dev->mac);

        char info_buf[4096];
        if (btctl_run(info_cmd, info_buf, sizeof(info_buf)) == 0) {
            const char *p;

            /* Paired: yes/no */
            p = strstr(info_buf, "Paired: ");
            if (p) dev->paired = (p[8] == 'y' || p[8] == 'Y');

            /* Connected: yes/no */
            p = strstr(info_buf, "Connected: ");
            if (p) dev->connected = (p[11] == 'y' || p[11] == 'Y');

            /* Trusted: yes/no */
            p = strstr(info_buf, "Trusted: ");
            if (p) dev->trusted = (p[9] == 'y' || p[9] == 'Y');

            /* Icon: audio-headset etc */
            p = strstr(info_buf, "Icon: ");
            if (p) {
                p += 6;
                int j = 0;
                while (*p && *p != '\n' && *p != '\r' && j < (int)sizeof(dev->icon) - 1)
                    dev->icon[j++] = *p++;
                dev->icon[j] = '\0';
            }

            /* Better name from info if available */
            p = strstr(info_buf, "Name: ");
            if (p) {
                p += 6;
                int j = 0;
                char temp_name[BT_NAME_LEN];
                while (*p && *p != '\n' && *p != '\r' && j < BT_NAME_LEN - 1)
                    temp_name[j++] = *p++;
                temp_name[j] = '\0';
                if (j > 0 && temp_name[0] != '\0')
                    strncpy(dev->name, temp_name, BT_NAME_LEN - 1);
            }
        }
    }

    return 0;
}

int bt_pair(const char *mac)
{
    if (!valid_mac(mac)) return -1;
    bt_diag("Pairing with %s", mac);

    /* Trust first, then pair. The --agent NoInputNoOutput flag on the CLI
     * handles "Just Works" pairing for headsets/speakers.
     * sleep 5 keeps bluetoothctl alive during the handshake. */
    char commands[256];
    snprintf(commands, sizeof(commands),
             "trust %s\npair %s",
             mac, mac);

    char buf[4096];
    btctl_interactive(commands, 6, buf, sizeof(buf));

    /* Verify pairing stuck */
    char info_cmd[64];
    snprintf(info_cmd, sizeof(info_cmd), "info %s", mac);
    char info_buf[4096];
    btctl_run(info_cmd, info_buf, sizeof(info_buf));
    if (strstr(info_buf, "Paired: yes"))
        { bt_diag("Pair OK: %s", mac); return 0; }

    bt_diag("Pair FAILED: %s (not confirmed)", mac);
    return -1;
}

int bt_trust(const char *mac)
{
    if (!valid_mac(mac)) return -1;
    char commands[128];
    snprintf(commands, sizeof(commands), "trust %s", mac);
    char buf[2048];
    btctl_interactive(commands, 2, buf, sizeof(buf));
    return 0;
}

int bt_connect(const char *mac)
{
    if (!valid_mac(mac)) return -1;
    bt_diag("Connecting to %s", mac);

    /* Trust + connect in a single session with the agent.
     * sleep 6 gives the A2DP profile time to negotiate. */
    char commands[256];
    snprintf(commands, sizeof(commands),
             "trust %s\nconnect %s",
             mac, mac);

    char buf[4096];
    btctl_interactive(commands, 6, buf, sizeof(buf));

    /* Verify it's actually connected */
    char info_cmd[64];
    snprintf(info_cmd, sizeof(info_cmd), "info %s", mac);
    char info_buf[4096];
    btctl_run(info_cmd, info_buf, sizeof(info_buf));
    if (strstr(info_buf, "Connected: yes"))
        { bt_diag("Connect OK: %s", mac); return 0; }

    bt_diag("Connect FAILED: %s (not confirmed)", mac);
    return -1;
}

int bt_disconnect(const char *mac)
{
    if (!valid_mac(mac)) return -1;
    bt_diag("Disconnecting %s", mac);
    char cmd[64];
    snprintf(cmd, sizeof(cmd), "disconnect %s", mac);
    return btctl_exec(cmd);
}

int bt_remove(const char *mac)
{
    if (!valid_mac(mac)) return -1;
    char cmd[64];
    snprintf(cmd, sizeof(cmd), "remove %s", mac);
    return btctl_exec(cmd);
}

int bt_get_volume(int *volume)
{
    /* Try PulseAudio first, then ALSA as fallback */
    FILE *fp = popen("pactl get-sink-volume @DEFAULT_SINK@ 2>/dev/null", "r");
    if (fp) {
        char line[256];
        while (fgets(line, sizeof(line), fp)) {
            /* Look for "Volume: front-left: 65536 / 100% / 0.00 dB" */
            char *pct = strstr(line, "/ ");
            if (pct) {
                pct += 2;
                *volume = atoi(pct);
                pclose(fp);
                return 0;
            }
        }
        pclose(fp);
    }

    /* ALSA fallback */
    fp = popen("amixer sget Master 2>/dev/null | grep -o '[0-9]*%' | head -1", "r");
    if (fp) {
        char line[64];
        if (fgets(line, sizeof(line), fp)) {
            *volume = atoi(line);
            pclose(fp);
            return 0;
        }
        pclose(fp);
    }

    *volume = -1;
    return -1;
}

int bt_set_volume(int volume)
{
    if (volume < 0) volume = 0;
    if (volume > 100) volume = 100;

    /* Try PulseAudio first */
    char cmd[128];
    snprintf(cmd, sizeof(cmd), "pactl set-sink-volume @DEFAULT_SINK@ %d%% 2>/dev/null", volume);
    int rc = system(cmd);
    if (rc == 0) return 0;

    /* ALSA fallback */
    snprintf(cmd, sizeof(cmd), "amixer sset Master %d%% 2>/dev/null", volume);
    rc = system(cmd);
    return (rc == 0) ? 0 : -1;
}

int bt_test_audio(void)
{
    /* Play a short test tone via the default audio sink.
     * speaker-test plays a tone for ~1 second then exits. */
    int rc = system("speaker-test -t sine -f 1000 -l 1 -p 1 >/dev/null 2>&1 &");
    if (rc != 0) {
        /* Fallback: generate a beep with aplay */
        rc = system("( for i in $(seq 1 8000); do printf '\\x80'; done | "
                    "aplay -f U8 -r 8000 -c 1 -q ) >/dev/null 2>&1 &");
    }
    return 0;
}

#else /* !USE_BT */

/* Stubs when Bluetooth support is not compiled in */

int bt_get_status(bt_adapter_status_t *status)
{
    memset(status, 0, sizeof(*status));
    return -1;
}
int bt_set_power(bool on) { (void)on; return -1; }
int bt_scan(int duration_sec) { (void)duration_sec; return -1; }
int bt_scan_off(void) { return -1; }
int bt_list_devices(bt_device_list_t *list) { memset(list, 0, sizeof(*list)); return -1; }
int bt_pair(const char *mac) { (void)mac; return -1; }
int bt_trust(const char *mac) { (void)mac; return -1; }
int bt_connect(const char *mac) { (void)mac; return -1; }
int bt_disconnect(const char *mac) { (void)mac; return -1; }
int bt_remove(const char *mac) { (void)mac; return -1; }
int bt_get_volume(int *volume) { *volume = -1; return -1; }
int bt_set_volume(int volume) { (void)volume; return -1; }
int bt_test_audio(void) { return -1; }

#endif /* USE_BT */
