/*
 * webserver.h - Embedded Web Server for P25 Phase 2 Decoder
 *
 * Provides a browser-based control interface using libmicrohttpd.
 * Build with WEB=1 to enable (requires libmicrohttpd-dev).
 *
 * Usage: ./p25p2_decoder --web [--web-port 8080]
 */

#ifndef WEBSERVER_H
#define WEBSERVER_H

#include <stdbool.h>
#include <stdint.h>
#include <sys/types.h>

/* Default port */
#define WEB_DEFAULT_PORT    8080

/* Activity log buffer */
#define WEB_LOG_LINES       200
#define WEB_LOG_LINE_LEN    256

/* Maximum line length for data lines (WBSPECTRUM, WATERFALL, CHANNELS).
 * A 512-bin WATERFALL line can be ~2100 chars.  Use 4096 for margin. */
#define DATA_LINE_MAX       4096

/* Waterfall ring buffer (pre-decimation wideband FFT rows) */
#define WF_ROWS             200     /* scrollback depth */
#define WF_COLS             512     /* bins per row — must match WF_FFT_BINS in fft.h */

/* Channel table entries (populated from CHANNELS: lines) */
#define MAX_WEB_CHANNELS    16
#define WEB_CHAN_STR_LEN    64

typedef struct {
    char status[16];                 /* CONTROL, ACTIVE, CALL, IDLE */
    char decoder[16];                /* P25-1, P25-2, NBFM */
    char from_str[32];               /* source radio ID or --- */
    char to_str[32];                 /* talkgroup ID or --- */
    char alias[WEB_CHAN_STR_LEN];    /* talkgroup alias or --- */
    char channel_str[16];            /* channel number or --- */
    double frequency;                /* MHz */
    char name[WEB_CHAN_STR_LEN];     /* channel name */
} web_channel_entry_t;

/* Web server state */
typedef struct {
    /* Server */
    void *daemon;               /* MHD_Daemon* */
    int port;
    char www_dir[512];          /* Path to www/ directory for static files */

    /* RadioReference credentials (set by web login) */
    char rr_username[128];
    char rr_password[128];
    bool rr_logged_in;
    char rr_expires[64];

    /* Decoder subprocess */
    pid_t decoder_pid;
    int decoder_pipe_fd;        /* Read end of stdout/stderr pipe */
    bool decoder_running;

    /* Activity log */
    char log_lines[WEB_LOG_LINES][WEB_LOG_LINE_LEN];
    int log_write_pos;
    int log_count;
    int log_read_pos;           /* For incremental reads by the client */

    /* Decoder status */
    uint16_t active_tg;
    uint32_t active_freq;

    /* FFT spectrum bins (0-99 scaled, 64 bins) — narrow-band (legacy) */
    int spectrum_bins[64];
    bool spectrum_valid;

    /* Wideband spectrum bins (0-99 scaled, WF_COLS=512 bins, pre-decimation) */
    int wideband_bins[WF_COLS];
    bool wideband_valid;

    /* Tuner metadata for frequency axis display */
    double tuner_center_freq;       /* Hz — SDR center frequency */
    double tuner_sample_rate;       /* Hz — SDR capture sample rate (= display bandwidth) */

    /* Waterfall */
    uint8_t wf_data[WF_ROWS][WF_COLS];     /* ring buffer of FFT rows */
    int wf_write_pos;                        /* next row to write */
    int wf_count;                            /* total rows stored (max WF_ROWS) */
    int wf_seq;                              /* monotonic sequence number */
    bool wf_enabled;                         /* controlled by web UI toggle */

    /* Channel table */
    web_channel_entry_t channels[MAX_WEB_CHANNELS];
    int channel_count;
} web_server_t;

/* Initialize web server state */
void web_init(web_server_t *ws);

/* Start the web server. Returns 0 on success. */
int web_start(web_server_t *ws, int port, const char *www_dir);

/* Stop the web server and clean up. */
void web_stop(web_server_t *ws);

/* Run web server main loop (blocks until SIGINT/SIGTERM). */
void web_run(web_server_t *ws);

#endif /* WEBSERVER_H */
