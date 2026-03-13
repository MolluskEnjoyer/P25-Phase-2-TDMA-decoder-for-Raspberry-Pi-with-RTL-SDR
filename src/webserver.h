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
