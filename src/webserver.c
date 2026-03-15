/*
 * webserver.c - Embedded Web Server for P25 Phase 2 Decoder
 *
 * Uses libmicrohttpd for HTTP, calls radioreference.c for RR API,
 * manages decoder as a subprocess via fork/exec.
 *
 * Build with -DUSE_WEB and link with -lmicrohttpd to enable.
 */

/* Need _XOPEN_SOURCE >= 500 for realpath, readlink, strcasecmp */
#ifndef _XOPEN_SOURCE
#define _XOPEN_SOURCE 500
#endif

#include "webserver.h"
#include "radioreference.h"
#include "bluetooth.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <ctype.h>
#include <signal.h>
#include <unistd.h>
#include <errno.h>
#include <fcntl.h>
#include <limits.h>
#include <pthread.h>
#include <sys/wait.h>

#ifdef USE_RTLSDR
#include <rtl-sdr.h>
#endif

#ifdef USE_WEB
#include <microhttpd.h>

/* External run flag from main.c */
extern volatile int g_running;

/* ---- JSON Helpers ---- */

/* Extract a string value for "key" from a flat JSON object */
static int json_get_str(const char *json, const char *key, char *out, size_t out_sz)
{
    char pat[128];
    snprintf(pat, sizeof(pat), "\"%s\"", key);
    const char *p = strstr(json, pat);
    if (!p) return -1;
    p += strlen(pat);
    while (*p && (*p == ' ' || *p == ':' || *p == '\t')) p++;
    if (*p != '"') return -1;
    p++;
    size_t i = 0;
    while (*p && *p != '"' && i < out_sz - 1) {
        if (*p == '\\' && *(p + 1)) { p++; out[i++] = *p++; }
        else { out[i++] = *p++; }
    }
    out[i] = '\0';
    return 0;
}

/* Extract an integer value for "key" */
static int json_get_int(const char *json, const char *key, int *out)
{
    char pat[128];
    snprintf(pat, sizeof(pat), "\"%s\"", key);
    const char *p = strstr(json, pat);
    if (!p) return -1;
    p += strlen(pat);
    while (*p && (*p == ' ' || *p == ':' || *p == '\t')) p++;
    /* Could be a string-encoded number: "123" or bare 123 */
    if (*p == '"') p++;
    *out = atoi(p);
    return 0;
}

/* Extract a boolean value for "key" */
static int json_get_bool(const char *json, const char *key, bool *out)
{
    char pat[128];
    snprintf(pat, sizeof(pat), "\"%s\"", key);
    const char *p = strstr(json, pat);
    if (!p) return -1;
    p += strlen(pat);
    while (*p && (*p == ' ' || *p == ':' || *p == '\t')) p++;
    *out = (*p == 't' || *p == 'T' || *p == '1');
    return 0;
}

/* Extract an integer array for "key": [1,2,3] */
static int json_get_int_array(const char *json, const char *key, int *out, int max, int *count)
{
    char pat[128];
    snprintf(pat, sizeof(pat), "\"%s\"", key);
    const char *p = strstr(json, pat);
    if (!p) return -1;
    p += strlen(pat);
    while (*p && *p != '[') p++;
    if (*p != '[') return -1;
    p++;
    *count = 0;
    while (*p && *p != ']' && *count < max) {
        while (*p && (*p == ' ' || *p == ',')) p++;
        if (*p == ']') break;
        out[(*count)++] = atoi(p);
        while (*p && *p != ',' && *p != ']') p++;
    }
    return 0;
}

/* Escape a string for JSON output */
static void json_escape(const char *in, char *out, size_t out_sz)
{
    size_t i = 0;
    while (*in && i < out_sz - 2) {
        if (*in == '"' || *in == '\\') {
            if (i + 2 >= out_sz) break;
            out[i++] = '\\';
        }
        if (*in == '\n') { if (i + 2 >= out_sz) break; out[i++] = '\\'; out[i++] = 'n'; in++; continue; }
        if (*in == '\r') { in++; continue; }
        out[i++] = *in++;
    }
    out[i] = '\0';
}

/* ---- Activity Log ---- */

static void log_add(web_server_t *ws, const char *line)
{
    strncpy(ws->log_lines[ws->log_write_pos], line, WEB_LOG_LINE_LEN - 1);
    ws->log_lines[ws->log_write_pos][WEB_LOG_LINE_LEN - 1] = '\0';
    ws->log_write_pos = (ws->log_write_pos + 1) % WEB_LOG_LINES;
    if (ws->log_count < WEB_LOG_LINES) ws->log_count++;
}

/* Parse decoder stdout lines for status info */
static void parse_log_line(web_server_t *ws, const char *line)
{
    /* FFT spectrum data — parse but don't add to log */
    if (strncmp(line, "SPECTRUM:", 9) == 0) {
        const char *p = line + 9;
        for (int i = 0; i < 64 && *p; i++) {
            ws->spectrum_bins[i] = atoi(p);
            while (*p && *p != ',') p++;
            if (*p == ',') p++;
        }
        ws->spectrum_valid = true;
        return; /* don't log spectrum lines */
    }

    /* Waterfall row data — store in ring buffer, don't add to log */
    if (strncmp(line, "WATERFALL:", 10) == 0) {
        if (!ws->wf_enabled) return;
        const char *p = line + 10;
        int row = ws->wf_write_pos;
        for (int i = 0; i < WF_COLS && *p; i++) {
            int v = atoi(p);
            if (v < 0) v = 0;
            if (v > 255) v = 255;
            ws->wf_data[row][i] = (uint8_t)v;
            while (*p && *p != ',') p++;
            if (*p == ',') p++;
        }
        ws->wf_write_pos = (row + 1) % WF_ROWS;
        if (ws->wf_count < WF_ROWS) ws->wf_count++;
        ws->wf_seq++;
        return; /* don't log waterfall lines */
    }

    /* Wideband spectrum data — 512 bins, 0-99 scaled */
    if (strncmp(line, "WBSPECTRUM:", 11) == 0) {
        const char *p = line + 11;
        for (int i = 0; i < WF_COLS && *p; i++) {
            ws->wideband_bins[i] = atoi(p);
            while (*p && *p != ',') p++;
            if (*p == ',') p++;
        }
        ws->wideband_valid = true;
        return;
    }

    /* Tuner metadata — center_freq,sample_rate */
    if (strncmp(line, "TUNER:", 6) == 0) {
        const char *p = line + 6;
        ws->tuner_center_freq = atof(p);
        while (*p && *p != ',') p++;
        if (*p == ',') p++;
        ws->tuner_sample_rate = atof(p);
        return;
    }

    /* Channel table data — parse pipe-delimited entries, don't add to log */
    if (strncmp(line, "CHANNELS:", 9) == 0) {
        const char *p = line + 9;
        ws->channel_count = 0;
        while (*p && ws->channel_count < MAX_WEB_CHANNELS) {
            web_channel_entry_t *ch = &ws->channels[ws->channel_count];
            memset(ch, 0, sizeof(*ch));
            /* Copy one entry (up to | or EOL) */
            char entry[512];
            int ei = 0;
            while (*p && *p != '|' && *p != '\n' && ei < (int)sizeof(entry) - 1)
                entry[ei++] = *p++;
            entry[ei] = '\0';
            if (*p == '|') p++;
            /* Split on commas: status,decoder,from,to,alias,chan,freq,name */
            char *fields[8];
            int fi = 0;
            char *ep = entry;
            fields[fi++] = ep;
            while (*ep && fi < 8) {
                if (*ep == ',') { *ep = '\0'; fields[fi++] = ep + 1; }
                ep++;
            }
            if (fi >= 8) {
                strncpy(ch->status, fields[0], sizeof(ch->status) - 1);
                strncpy(ch->decoder, fields[1], sizeof(ch->decoder) - 1);
                strncpy(ch->from_str, fields[2], sizeof(ch->from_str) - 1);
                strncpy(ch->to_str, fields[3], sizeof(ch->to_str) - 1);
                strncpy(ch->alias, fields[4], sizeof(ch->alias) - 1);
                strncpy(ch->channel_str, fields[5], sizeof(ch->channel_str) - 1);
                ch->frequency = atof(fields[6]);
                strncpy(ch->name, fields[7], sizeof(ch->name) - 1);
                ws->channel_count++;
            }
        }
        return;
    }

    /* Look for "CALL START: TG=1234 ... FREQ=851.2125 MHz" */
    const char *tg_ptr = strstr(line, "TG=");
    if (tg_ptr) ws->active_tg = (uint16_t)atoi(tg_ptr + 3);

    const char *freq_ptr = strstr(line, "FREQ=");
    if (freq_ptr) ws->active_freq = (uint32_t)(atof(freq_ptr + 5) * 1e6);

    if (strstr(line, "CALL END")) {
        ws->active_tg = 0;
        ws->active_freq = 0;
    }
}

/* ---- Decoder Subprocess ---- */

static void *log_reader_thread(void *arg)
{
    web_server_t *ws = (web_server_t *)arg;
    char buf[DATA_LINE_MAX];  /* large enough for 512-bin WATERFALL/WBSPECTRUM lines */
    FILE *fp = fdopen(ws->decoder_pipe_fd, "r");
    if (!fp) return NULL;

    while (fgets(buf, sizeof(buf), fp)) {
        /* Strip trailing newline */
        size_t len = strlen(buf);
        while (len > 0 && (buf[len - 1] == '\n' || buf[len - 1] == '\r'))
            buf[--len] = '\0';
        if (len > 0) {
            /* Parse first — spectrum, waterfall, and channel lines are handled and skipped */
            if (strncmp(buf, "SPECTRUM:", 9) == 0) {
                parse_log_line(ws, buf);
            } else if (strncmp(buf, "WATERFALL:", 10) == 0) {
                parse_log_line(ws, buf);
            } else if (strncmp(buf, "WBSPECTRUM:", 11) == 0) {
                parse_log_line(ws, buf);
            } else if (strncmp(buf, "TUNER:", 6) == 0) {
                parse_log_line(ws, buf);
            } else if (strncmp(buf, "CHANNELS:", 9) == 0) {
                parse_log_line(ws, buf);
            } else {
                log_add(ws, buf);
                parse_log_line(ws, buf);
            }
        }
    }
    fclose(fp);
    return NULL;
}

static int start_decoder(web_server_t *ws, const char *body)
{
    if (ws->decoder_running) return -1;

    /* Parse settings from JSON */
    char freq_str[32] = {0};
    int tgs[64], tg_count = 0;
    bool follow_all = false;
    int device = 0, gain = 0, volume = 80;

    json_get_str(body, "control_freq", freq_str, sizeof(freq_str));
    json_get_int_array(body, "talkgroups", tgs, 64, &tg_count);
    json_get_bool(body, "follow_all", &follow_all);
    json_get_int(body, "device", &device);
    json_get_int(body, "gain", &gain);
    json_get_int(body, "volume", &volume);

    if (freq_str[0] == '\0') return -1;

    /* Get path to our own binary */
    char exe_path[PATH_MAX];
    ssize_t len = readlink("/proc/self/exe", exe_path, sizeof(exe_path) - 1);
    if (len <= 0) return -1;
    exe_path[len] = '\0';

    /* Build argument list */
    char *argv[128];
    char tg_strs[64][12];
    char dev_str[8], vol_str[8];
    int argc = 0;

    char gain_str[8], ppm_str[8];
    int ppm = 0;
    json_get_int(body, "ppm", &ppm);

    argv[argc++] = exe_path;
    argv[argc++] = "--rtlsdr";
    argv[argc++] = "--trunk";
    argv[argc++] = "--control-freq";
    argv[argc++] = freq_str;

    snprintf(dev_str, sizeof(dev_str), "%d", device);
    argv[argc++] = "--rtl-device";
    argv[argc++] = dev_str;

    if (gain > 0) {
        snprintf(gain_str, sizeof(gain_str), "%d", gain);
        argv[argc++] = "--rtl-gain";
        argv[argc++] = gain_str;
    }

    if (ppm != 0) {
        snprintf(ppm_str, sizeof(ppm_str), "%d", ppm);
        argv[argc++] = "--rtl-ppm";
        argv[argc++] = ppm_str;
    }

    if (follow_all) {
        argv[argc++] = "--follow-all";
    } else {
        for (int i = 0; i < tg_count && argc < 120; i++) {
            snprintf(tg_strs[i], sizeof(tg_strs[i]), "%d", tgs[i]);
            argv[argc++] = "-g";
            argv[argc++] = tg_strs[i];
        }
    }

    argv[argc++] = "--audio";
    snprintf(vol_str, sizeof(vol_str), "%d", volume);
    argv[argc++] = "--volume";
    argv[argc++] = vol_str;
    argv[argc++] = "-v";
    argv[argc] = NULL;

    /* Create pipe for stdout/stderr capture */
    int pipefd[2];
    if (pipe(pipefd) != 0) return -1;

    pid_t pid = fork();
    if (pid < 0) {
        close(pipefd[0]);
        close(pipefd[1]);
        return -1;
    }

    if (pid == 0) {
        /* Child process */
        close(pipefd[0]);
        dup2(pipefd[1], STDOUT_FILENO);
        dup2(pipefd[1], STDERR_FILENO);
        close(pipefd[1]);
        execv(exe_path, argv);
        _exit(127);
    }

    /* Parent */
    close(pipefd[1]);
    ws->decoder_pid = pid;
    ws->decoder_pipe_fd = pipefd[0];
    ws->decoder_running = true;
    ws->active_tg = 0;
    ws->active_freq = 0;

    /* Set pipe to non-blocking isn't needed since reader thread blocks */
    log_add(ws, "Decoder started");

    /* Start log reader thread */
    pthread_t tid;
    pthread_create(&tid, NULL, log_reader_thread, ws);
    pthread_detach(tid);

    return 0;
}

static int stop_decoder(web_server_t *ws)
{
    if (!ws->decoder_running || ws->decoder_pid <= 0) return -1;

    kill(ws->decoder_pid, SIGTERM);
    int status;
    waitpid(ws->decoder_pid, &status, 0);

    if (ws->decoder_pipe_fd >= 0) {
        close(ws->decoder_pipe_fd);
        ws->decoder_pipe_fd = -1;
    }

    ws->decoder_pid = -1;
    ws->decoder_running = false;
    ws->active_tg = 0;
    ws->active_freq = 0;
    log_add(ws, "Decoder stopped");

    /* Allow USB device time to fully release before any restart.
     * RTL-SDR on Raspberry Pi needs ~1 second after close before
     * the device can be reopened reliably. */
    usleep(1500000);  /* 1.5 seconds */

    return 0;
}

/* ---- HTTP Response Helpers ---- */

static int send_response(struct MHD_Connection *conn, int status,
                         const char *content_type, const char *body)
{
    struct MHD_Response *resp = MHD_create_response_from_buffer(
        strlen(body), (void *)body, MHD_RESPMEM_MUST_COPY);
    MHD_add_response_header(resp, "Content-Type", content_type);
    MHD_add_response_header(resp, "Cache-Control", "no-cache");
    int ret = MHD_queue_response(conn, status, resp);
    MHD_destroy_response(resp);
    return ret;
}

static int send_json(struct MHD_Connection *conn, int status, const char *json)
{
    return send_response(conn, status, "application/json", json);
}

static int send_json_error(struct MHD_Connection *conn, int status, const char *msg)
{
    char buf[512];
    char esc[256];
    json_escape(msg, esc, sizeof(esc));
    snprintf(buf, sizeof(buf), "{\"error\":\"%s\"}", esc);
    return send_json(conn, status, buf);
}

/* ---- Static File Serving ---- */

static const char *get_mime_type(const char *path)
{
    const char *ext = strrchr(path, '.');
    if (!ext) return "application/octet-stream";
    if (strcasecmp(ext, ".html") == 0) return "text/html;charset=UTF-8";
    if (strcasecmp(ext, ".css") == 0) return "text/css";
    if (strcasecmp(ext, ".js") == 0) return "application/javascript";
    if (strcasecmp(ext, ".json") == 0) return "application/json";
    if (strcasecmp(ext, ".png") == 0) return "image/png";
    if (strcasecmp(ext, ".ico") == 0) return "image/x-icon";
    if (strcasecmp(ext, ".svg") == 0) return "image/svg+xml";
    return "application/octet-stream";
}

static int serve_file(struct MHD_Connection *conn, web_server_t *ws, const char *url_path)
{
    /* Default to index.html */
    if (strcmp(url_path, "/") == 0) url_path = "/index.html";

    /* Build filesystem path and validate (prevent path traversal) */
    char filepath[PATH_MAX];
    snprintf(filepath, sizeof(filepath), "%s%s", ws->www_dir, url_path);

    char resolved[PATH_MAX], www_resolved[PATH_MAX];
    if (!realpath(filepath, resolved) || !realpath(ws->www_dir, www_resolved))
        return send_json_error(conn, 404, "Not found");

    if (strncmp(resolved, www_resolved, strlen(www_resolved)) != 0)
        return send_json_error(conn, 403, "Forbidden");

    FILE *f = fopen(resolved, "rb");
    if (!f) return send_json_error(conn, 404, "Not found");

    fseek(f, 0, SEEK_END);
    long size = ftell(f);
    fseek(f, 0, SEEK_SET);

    if (size <= 0 || size > 10 * 1024 * 1024) {
        fclose(f);
        return send_json_error(conn, 500, "File too large or empty");
    }

    char *buf = malloc((size_t)size);
    if (!buf) { fclose(f); return send_json_error(conn, 500, "Out of memory"); }
    fread(buf, 1, (size_t)size, f);
    fclose(f);

    struct MHD_Response *resp = MHD_create_response_from_buffer(
        (size_t)size, buf, MHD_RESPMEM_MUST_FREE);
    MHD_add_response_header(resp, "Content-Type", get_mime_type(url_path));
    int ret = MHD_queue_response(conn, 200, resp);
    MHD_destroy_response(resp);
    return ret;
}

/* ---- API Route Handlers ---- */

static int api_rr_login(struct MHD_Connection *conn, web_server_t *ws, const char *body)
{
    char user[128] = {0}, pass[128] = {0};
    json_get_str(body, "username", user, sizeof(user));
    json_get_str(body, "password", pass, sizeof(pass));

    if (user[0] == '\0' || pass[0] == '\0')
        return send_json_error(conn, 400, "Username and password required");

    rr_credentials_t creds;
    memset(&creds, 0, sizeof(creds));
    strncpy(creds.username, user, sizeof(creds.username) - 1);
    strncpy(creds.password, pass, sizeof(creds.password) - 1);

    if (rr_login_ex(&creds, ws->rr_expires, sizeof(ws->rr_expires)) != 0)
        return send_json_error(conn, 401, "Login failed. Check credentials and premium status.");

    strncpy(ws->rr_username, user, sizeof(ws->rr_username) - 1);
    strncpy(ws->rr_password, pass, sizeof(ws->rr_password) - 1);
    ws->rr_logged_in = true;

    /* Try to get expiration from cached response - rr_login already printed it */
    /* For now, return what we know */
    char resp_json[512];
    char esc_user[128];
    json_escape(user, esc_user, sizeof(esc_user));
    snprintf(resp_json, sizeof(resp_json),
             "{\"ok\":true,\"username\":\"%s\",\"expires\":\"%s\"}",
             esc_user, ws->rr_expires[0] ? ws->rr_expires : "unknown");
    return send_json(conn, 200, resp_json);
}

static int api_rr_logout(struct MHD_Connection *conn, web_server_t *ws)
{
    ws->rr_logged_in = false;
    ws->rr_username[0] = '\0';
    ws->rr_password[0] = '\0';
    return send_json(conn, 200, "{\"ok\":true}");
}

static rr_credentials_t get_creds(web_server_t *ws)
{
    rr_credentials_t c;
    memset(&c, 0, sizeof(c));
    strncpy(c.username, ws->rr_username, sizeof(c.username) - 1);
    strncpy(c.password, ws->rr_password, sizeof(c.password) - 1);
    return c;
}

static int api_rr_zip(struct MHD_Connection *conn, web_server_t *ws)
{
    if (!ws->rr_logged_in)
        return send_json_error(conn, 401, "Not logged in");

    const char *code = MHD_lookup_connection_value(conn, MHD_GET_ARGUMENT_KIND, "code");
    if (!code) return send_json_error(conn, 400, "Missing 'code' parameter");

    int zipcode = atoi(code);
    if (zipcode < 10000 || zipcode > 99999)
        return send_json_error(conn, 400, "Invalid zip code");

    rr_credentials_t creds = get_creds(ws);
    rr_zipinfo_t info;
    if (rr_get_zipinfo(&creds, zipcode, &info) != 0)
        return send_json_error(conn, 500, "Zip code lookup failed");

    char county_esc[256], state_esc[128];
    json_escape(info.county_name, county_esc, sizeof(county_esc));
    json_escape(info.state_name, state_esc, sizeof(state_esc));

    char resp[512];
    snprintf(resp, sizeof(resp),
             "{\"county_id\":%d,\"state_id\":%d,\"county_name\":\"%s\",\"state_name\":\"%s\",\"lat\":%.4f,\"lon\":%.4f}",
             info.county_id, info.state_id, county_esc, state_esc, info.lat, info.lon);
    return send_json(conn, 200, resp);
}

static int api_rr_systems(struct MHD_Connection *conn, web_server_t *ws)
{
    if (!ws->rr_logged_in)
        return send_json_error(conn, 401, "Not logged in");

    const char *cid = MHD_lookup_connection_value(conn, MHD_GET_ARGUMENT_KIND, "county_id");
    if (!cid) return send_json_error(conn, 400, "Missing 'county_id' parameter");

    rr_credentials_t creds = get_creds(ws);
    rr_system_list_t *sys_list = malloc(sizeof(rr_system_list_t));
    if (!sys_list) return send_json_error(conn, 500, "Out of memory");

    if (rr_get_county_systems(&creds, atoi(cid), sys_list) != 0) {
        free(sys_list);
        return send_json_error(conn, 500, "System lookup failed");
    }

    /* Build JSON response */
    size_t buf_sz = 64 + sys_list->num_systems * 400;
    char *buf = malloc(buf_sz);
    if (!buf) { free(sys_list); return send_json_error(conn, 500, "Out of memory"); }

    int pos = snprintf(buf, buf_sz, "{\"systems\":[");
    for (int i = 0; i < sys_list->num_systems; i++) {
        char name_esc[512], type_esc[128];
        json_escape(sys_list->systems[i].name, name_esc, sizeof(name_esc));
        json_escape(sys_list->systems[i].type_name, type_esc, sizeof(type_esc));
        pos += snprintf(buf + pos, buf_sz - (size_t)pos,
                        "%s{\"system_id\":%d,\"name\":\"%s\",\"type_name\":\"%s\"}",
                        i > 0 ? "," : "",
                        sys_list->systems[i].system_id, name_esc, type_esc);
    }
    pos += snprintf(buf + pos, buf_sz - (size_t)pos, "]}");

    int ret = send_json(conn, 200, buf);
    free(buf);
    free(sys_list);
    return ret;
}

static int api_rr_talkgroups(struct MHD_Connection *conn, web_server_t *ws)
{
    if (!ws->rr_logged_in)
        return send_json_error(conn, 401, "Not logged in");

    const char *sid = MHD_lookup_connection_value(conn, MHD_GET_ARGUMENT_KIND, "system_id");
    if (!sid) return send_json_error(conn, 400, "Missing 'system_id' parameter");

    rr_credentials_t creds = get_creds(ws);
    rr_talkgroup_list_t *tg_list = malloc(sizeof(rr_talkgroup_list_t));
    if (!tg_list) return send_json_error(conn, 500, "Out of memory");

    if (rr_get_talkgroups(&creds, atoi(sid), tg_list) != 0) {
        free(tg_list);
        return send_json_error(conn, 500, "Talkgroup lookup failed");
    }

    /* Also cache to CSV */
    rr_cache_save(".", atoi(sid), tg_list);

    /* Build JSON - can be large */
    size_t buf_sz = 64 + (size_t)tg_list->num_talkgroups * 512;
    char *buf = malloc(buf_sz);
    if (!buf) { free(tg_list); return send_json_error(conn, 500, "Out of memory"); }

    int pos = snprintf(buf, buf_sz, "{\"talkgroups\":[");
    for (int i = 0; i < tg_list->num_talkgroups; i++) {
        rr_talkgroup_t *tg = &tg_list->talkgroups[i];
        char alpha_esc[128], desc_esc[512], tag_esc[128];
        json_escape(tg->alpha_tag, alpha_esc, sizeof(alpha_esc));
        json_escape(tg->description, desc_esc, sizeof(desc_esc));
        json_escape(tg->tag, tag_esc, sizeof(tag_esc));
        pos += snprintf(buf + pos, buf_sz - (size_t)pos,
                        "%s{\"tg_dec\":%d,\"alpha_tag\":\"%s\",\"description\":\"%s\","
                        "\"mode\":\"%c\",\"encryption\":%d,\"tag\":\"%s\"}",
                        i > 0 ? "," : "",
                        tg->tg_dec, alpha_esc, desc_esc,
                        (char)tg->mode, tg->encryption, tag_esc);
    }
    pos += snprintf(buf + pos, buf_sz - (size_t)pos, "],\"count\":%d}", tg_list->num_talkgroups);

    int ret = send_json(conn, 200, buf);
    free(buf);
    free(tg_list);
    return ret;
}

static int api_rr_sites(struct MHD_Connection *conn, web_server_t *ws)
{
    if (!ws->rr_logged_in)
        return send_json_error(conn, 401, "Not logged in");

    const char *sid = MHD_lookup_connection_value(conn, MHD_GET_ARGUMENT_KIND, "system_id");
    if (!sid) return send_json_error(conn, 400, "Missing 'system_id' parameter");

    rr_credentials_t creds = get_creds(ws);
    rr_site_list_t *site_list = malloc(sizeof(rr_site_list_t));
    if (!site_list) return send_json_error(conn, 500, "Out of memory");

    if (rr_get_sites(&creds, atoi(sid), site_list) != 0) {
        free(site_list);
        return send_json_error(conn, 500, "Site lookup failed");
    }

    /* Build JSON */
    size_t buf_sz = 64 + (size_t)site_list->num_sites * 2048;
    char *buf = malloc(buf_sz);
    if (!buf) { free(site_list); return send_json_error(conn, 500, "Out of memory"); }

    int pos = snprintf(buf, buf_sz, "{\"sites\":[");
    for (int i = 0; i < site_list->num_sites; i++) {
        rr_site_t *s = &site_list->sites[i];
        char desc_esc[512];
        json_escape(s->description, desc_esc, sizeof(desc_esc));
        pos += snprintf(buf + pos, buf_sz - (size_t)pos,
                        "%s{\"site_id\":%d,\"site_number\":%d,\"description\":\"%s\","
                        "\"rfss\":%d,\"freqs\":[",
                        i > 0 ? "," : "",
                        s->site_id, s->site_number, desc_esc, s->rfss);
        for (int j = 0; j < s->num_freqs; j++) {
            pos += snprintf(buf + pos, buf_sz - (size_t)pos,
                            "%s{\"frequency\":%.4f,\"is_control\":%s}",
                            j > 0 ? "," : "",
                            s->freqs[j].frequency,
                            s->freqs[j].is_control ? "true" : "false");
        }
        pos += snprintf(buf + pos, buf_sz - (size_t)pos, "]}");
    }
    pos += snprintf(buf + pos, buf_sz - (size_t)pos, "]}");

    int ret = send_json(conn, 200, buf);
    free(buf);
    free(site_list);
    return ret;
}

static int api_decoder_start(struct MHD_Connection *conn, web_server_t *ws, const char *body)
{
    if (ws->decoder_running)
        return send_json_error(conn, 409, "Decoder already running");

    if (start_decoder(ws, body) != 0)
        return send_json_error(conn, 500, "Failed to start decoder");

    return send_json(conn, 200, "{\"ok\":true}");
}

static int api_decoder_stop(struct MHD_Connection *conn, web_server_t *ws)
{
    if (!ws->decoder_running)
        return send_json_error(conn, 409, "Decoder not running");

    if (stop_decoder(ws) != 0)
        return send_json_error(conn, 500, "Failed to stop decoder");

    return send_json(conn, 200, "{\"ok\":true}");
}

static int api_decoder_status(struct MHD_Connection *conn, web_server_t *ws)
{
    /* Check if subprocess is still alive */
    if (ws->decoder_running && ws->decoder_pid > 0) {
        int status;
        pid_t result = waitpid(ws->decoder_pid, &status, WNOHANG);
        if (result > 0) {
            /* Process exited */
            ws->decoder_running = false;
            ws->decoder_pid = -1;
            if (ws->decoder_pipe_fd >= 0) {
                close(ws->decoder_pipe_fd);
                ws->decoder_pipe_fd = -1;
            }
            log_add(ws, "Decoder process exited");
        }
    }

    /* Build log JSON - send recent lines */
    char log_json[WEB_LOG_LINES * (WEB_LOG_LINE_LEN + 16)];
    int pos = 0;
    pos += snprintf(log_json + pos, sizeof(log_json) - (size_t)pos, "[");
    int start = ws->log_read_pos;
    int count = 0;
    while (start != ws->log_write_pos && count < 50) {
        char esc[WEB_LOG_LINE_LEN * 2];
        json_escape(ws->log_lines[start], esc, sizeof(esc));
        pos += snprintf(log_json + pos, sizeof(log_json) - (size_t)pos,
                        "%s\"%s\"", count > 0 ? "," : "", esc);
        start = (start + 1) % WEB_LOG_LINES;
        count++;
    }
    pos += snprintf(log_json + pos, sizeof(log_json) - (size_t)pos, "]");
    ws->log_read_pos = ws->log_write_pos;

    /* Build channels JSON */
    char chan_json[MAX_WEB_CHANNELS * 320 + 64];
    int cpos = 0;
    cpos += snprintf(chan_json + cpos, sizeof(chan_json) - (size_t)cpos, "[");
    for (int i = 0; i < ws->channel_count && i < MAX_WEB_CHANNELS; i++) {
        web_channel_entry_t *ch = &ws->channels[i];
        char se[32], de[32], fe[64], te[64], ae[128], ce[32], ne[128];
        json_escape(ch->status, se, sizeof(se));
        json_escape(ch->decoder, de, sizeof(de));
        json_escape(ch->from_str, fe, sizeof(fe));
        json_escape(ch->to_str, te, sizeof(te));
        json_escape(ch->alias, ae, sizeof(ae));
        json_escape(ch->channel_str, ce, sizeof(ce));
        json_escape(ch->name, ne, sizeof(ne));
        cpos += snprintf(chan_json + cpos, sizeof(chan_json) - (size_t)cpos,
                         "%s{\"status\":\"%s\",\"decoder\":\"%s\",\"from\":\"%s\","
                         "\"to\":\"%s\",\"alias\":\"%s\",\"channel\":\"%s\","
                         "\"frequency\":%.4f,\"name\":\"%s\"}",
                         i > 0 ? "," : "",
                         se, de, fe, te, ae, ce, ch->frequency, ne);
    }
    cpos += snprintf(chan_json + cpos, sizeof(chan_json) - (size_t)cpos, "]");

    size_t resp_sz = sizeof(log_json) + sizeof(chan_json) + 256;
    char *resp = malloc(resp_sz);
    if (!resp) return send_json_error(conn, 500, "Out of memory");
    snprintf(resp, resp_sz,
             "{\"running\":%s,\"active_tg\":%u,\"active_freq\":%u,\"channels\":%s,\"log\":%s}",
             ws->decoder_running ? "true" : "false",
             ws->active_tg, ws->active_freq, chan_json, log_json);
    int ret = send_json(conn, 200, resp);
    free(resp);
    return ret;
}

static int api_decoder_spectrum(struct MHD_Connection *conn, web_server_t *ws)
{
    /* Prefer wideband spectrum (512 bins from pre-decimation data) when available */
    if (ws->wideband_valid) {
        /* Response: {"bins":[...],"wideband":true,"center_freq":N,"sample_rate":N} */
        char resp[4096];
        int pos = 0;
        pos += snprintf(resp + pos, sizeof(resp) - (size_t)pos,
                        "{\"bins\":[");
        for (int i = 0; i < WF_COLS; i++) {
            pos += snprintf(resp + pos, sizeof(resp) - (size_t)pos,
                            "%s%d", i ? "," : "", ws->wideband_bins[i]);
        }
        pos += snprintf(resp + pos, sizeof(resp) - (size_t)pos,
                        "],\"wideband\":true,\"center_freq\":%.0f,\"sample_rate\":%.0f}",
                        ws->tuner_center_freq, ws->tuner_sample_rate);
        return send_json(conn, 200, resp);
    }

    /* Fallback to narrow-band 64-bin spectrum */
    if (!ws->spectrum_valid) {
        return send_json(conn, 200, "{\"bins\":[]}");
    }
    char resp[512];
    int pos = 0;
    pos += snprintf(resp + pos, sizeof(resp) - (size_t)pos, "{\"bins\":[");
    for (int i = 0; i < 64; i++) {
        pos += snprintf(resp + pos, sizeof(resp) - (size_t)pos,
                        "%s%d", i ? "," : "", ws->spectrum_bins[i]);
    }
    pos += snprintf(resp + pos, sizeof(resp) - (size_t)pos, "]}");
    return send_json(conn, 200, resp);
}

/* ---- Waterfall API ---- */

static int api_waterfall_data(struct MHD_Connection *conn, web_server_t *ws)
{
    /* Return recent waterfall rows as JSON: {"seq":N,"enabled":true,"rows":[[v,...],...]}.
     * Client sends ?since=N, we return rows newer than that sequence number.
     * If since is 0 or missing, return all available rows. */
    const char *since_str = MHD_lookup_connection_value(conn, MHD_GET_ARGUMENT_KIND, "since");
    int since = since_str ? atoi(since_str) : 0;

    if (!ws->wf_enabled || ws->wf_count == 0 || ws->wf_seq <= since) {
        /* No new data */
        char resp[64];
        snprintf(resp, sizeof(resp), "{\"seq\":%d,\"enabled\":%s,\"rows\":[]}",
                 ws->wf_seq, ws->wf_enabled ? "true" : "false");
        return send_json(conn, 200, resp);
    }

    /* How many new rows since the client last fetched? */
    int new_rows = ws->wf_seq - since;
    if (new_rows > ws->wf_count) new_rows = ws->wf_count;
    if (new_rows > WF_ROWS) new_rows = WF_ROWS;

    /* Build response — each row is ~1000 chars, allocate generously */
    size_t buf_sz = 64 + (size_t)new_rows * (WF_COLS * 4 + 8);
    char *buf = malloc(buf_sz);
    if (!buf) return send_json(conn, 200, "{\"seq\":0,\"rows\":[]}");

    int pos = snprintf(buf, buf_sz, "{\"seq\":%d,\"enabled\":true,\"rows\":[", ws->wf_seq);

    /* Walk backwards from write_pos to get rows in chronological order */
    int start = (ws->wf_write_pos - new_rows + WF_ROWS) % WF_ROWS;
    for (int r = 0; r < new_rows; r++) {
        int idx = (start + r) % WF_ROWS;
        pos += snprintf(buf + pos, buf_sz - (size_t)pos, "%s[", r ? "," : "");
        for (int c = 0; c < WF_COLS; c++) {
            pos += snprintf(buf + pos, buf_sz - (size_t)pos,
                            "%s%d", c ? "," : "", ws->wf_data[idx][c]);
        }
        pos += snprintf(buf + pos, buf_sz - (size_t)pos, "]");
    }
    pos += snprintf(buf + pos, buf_sz - (size_t)pos, "]}");

    int ret = send_json(conn, 200, buf);
    free(buf);
    return ret;
}

static int api_waterfall_toggle(struct MHD_Connection *conn, web_server_t *ws)
{
    ws->wf_enabled = !ws->wf_enabled;
    /* Reset buffer when enabling to start fresh */
    if (ws->wf_enabled) {
        ws->wf_write_pos = 0;
        ws->wf_count = 0;
        ws->wf_seq = 0;
    }
    char resp[64];
    snprintf(resp, sizeof(resp), "{\"enabled\":%s}", ws->wf_enabled ? "true" : "false");
    return send_json(conn, 200, resp);
}

/* ---- RTL-SDR Device Enumeration ---- */

static int api_rtlsdr_devices(struct MHD_Connection *conn)
{
#ifdef USE_RTLSDR
    int count = rtlsdr_get_device_count();

    size_t buf_sz = 256 + (size_t)count * 256;
    char *buf = malloc(buf_sz);
    if (!buf) return send_json_error(conn, 500, "Out of memory");

    int pos = snprintf(buf, buf_sz, "{\"count\":%d,\"available\":true,\"devices\":[", count);
    for (int i = 0; i < count; i++) {
        const char *name = rtlsdr_get_device_name((uint32_t)i);
        char name_esc[128];
        json_escape(name ? name : "Unknown", name_esc, sizeof(name_esc));

        /* Try to get USB strings for richer info */
        char manufact[256] = {0}, product[256] = {0}, serial[256] = {0};
        rtlsdr_get_device_usb_strings((uint32_t)i, manufact, product, serial);
        char mfg_esc[128], prod_esc[128], ser_esc[128];
        json_escape(manufact[0] ? manufact : "Unknown", mfg_esc, sizeof(mfg_esc));
        json_escape(product[0] ? product : "Unknown", prod_esc, sizeof(prod_esc));
        json_escape(serial[0] ? serial : "", ser_esc, sizeof(ser_esc));

        pos += snprintf(buf + pos, buf_sz - (size_t)pos,
                        "%s{\"index\":%d,\"name\":\"%s\","
                        "\"manufacturer\":\"%s\",\"product\":\"%s\",\"serial\":\"%s\"}",
                        i > 0 ? "," : "", i, name_esc,
                        mfg_esc, prod_esc, ser_esc);
    }
    pos += snprintf(buf + pos, buf_sz - (size_t)pos, "]}");

    int ret = send_json(conn, 200, buf);
    free(buf);
    return ret;
#else
    return send_json(conn, 200, "{\"count\":0,\"available\":false,\"devices\":[]}");
#endif
}

/* ---- RTL-SDR Device Test ---- */

static int api_rtlsdr_test(struct MHD_Connection *conn, const char *body)
{
#ifdef USE_RTLSDR
    int dev_index = 0;
    json_get_int(body, "device", &dev_index);

    int dev_count = rtlsdr_get_device_count();
    if (dev_count == 0) {
        return send_json(conn, 200,
            "{\"ok\":false,\"error\":\"No RTL-SDR devices detected. Check USB connection.\","
            "\"step\":\"enumerate\",\"device_count\":0}");
    }
    if (dev_index < 0 || dev_index >= dev_count) {
        char err[256];
        snprintf(err, sizeof(err),
            "{\"ok\":false,\"error\":\"Device index %d invalid. Found %d device(s).\","
            "\"step\":\"validate\",\"device_count\":%d}",
            dev_index, dev_count, dev_count);
        return send_json(conn, 200, err);
    }

    /* Step 1: Get device info before opening */
    const char *dev_name = rtlsdr_get_device_name((uint32_t)dev_index);
    char manufact[256] = {0}, product[256] = {0}, serial[256] = {0};
    rtlsdr_get_device_usb_strings((uint32_t)dev_index, manufact, product, serial);

    /* Step 2: Try to open the device */
    rtlsdr_dev_t *dev = NULL;
    int rc = rtlsdr_open(&dev, (uint32_t)dev_index);
    if (rc != 0 || !dev) {
        char resp[1024];
        char name_esc[128];
        json_escape(dev_name ? dev_name : "Unknown", name_esc, sizeof(name_esc));
        snprintf(resp, sizeof(resp),
            "{\"ok\":false,\"error\":\"Failed to open device #%d (%s). Error code: %d. "
            "Device may be in use or require permissions (try: sudo rmmod dvb_usb_rtl28xxu).\","
            "\"step\":\"open\",\"device_count\":%d,\"device_name\":\"%s\"}",
            dev_index, name_esc, rc, dev_count, name_esc);
        return send_json(conn, 200, resp);
    }

    /* Step 3: Get tuner type */
    enum rtlsdr_tuner tuner = rtlsdr_get_tuner_type(dev);
    const char *tuner_name;
    switch (tuner) {
        case RTLSDR_TUNER_E4000:  tuner_name = "E4000"; break;
        case RTLSDR_TUNER_FC0012: tuner_name = "FC0012"; break;
        case RTLSDR_TUNER_FC0013: tuner_name = "FC0013"; break;
        case RTLSDR_TUNER_FC2580: tuner_name = "FC2580"; break;
        case RTLSDR_TUNER_R820T:  tuner_name = "R820T"; break;
        case RTLSDR_TUNER_R828D:  tuner_name = "R828D"; break;
        default:                  tuner_name = "Unknown"; break;
    }

    /* Step 4: Configure for a basic test read */
    int sr_ok = rtlsdr_set_sample_rate(dev, 2048000);       /* 2.048 MSPS */
    int freq_ok = rtlsdr_set_center_freq(dev, 100000000);   /* 100 MHz FM */
    int gain_ok = rtlsdr_set_tuner_gain_mode(dev, 0);       /* auto gain */

    /* Step 5: Try to read samples */
    bool samples_ok = false;
    int samples_read = 0;
    int buf_reset = rtlsdr_reset_buffer(dev);
    if (buf_reset == 0) {
        uint8_t sample_buf[4096];
        int n_read = 0;
        int read_rc = rtlsdr_read_sync(dev, sample_buf, sizeof(sample_buf), &n_read);
        if (read_rc == 0 && n_read > 0) {
            samples_ok = true;
            samples_read = n_read;
        }
    }

    /* Step 6: Get available gain values */
    int gains[64];
    int num_gains = rtlsdr_get_tuner_gains(dev, gains);
    if (num_gains < 0) num_gains = 0;
    if (num_gains > 64) num_gains = 64;

    /* Done - close device */
    rtlsdr_close(dev);

    /* Build response */
    size_t buf_sz = 2048;
    char *buf = malloc(buf_sz);
    if (!buf) return send_json_error(conn, 500, "Out of memory");

    char name_esc[128], mfg_esc[128], prod_esc[128], ser_esc[128], tuner_esc[64];
    json_escape(dev_name ? dev_name : "Unknown", name_esc, sizeof(name_esc));
    json_escape(manufact[0] ? manufact : "Unknown", mfg_esc, sizeof(mfg_esc));
    json_escape(product[0] ? product : "Unknown", prod_esc, sizeof(prod_esc));
    json_escape(serial[0] ? serial : "", ser_esc, sizeof(ser_esc));
    json_escape(tuner_name, tuner_esc, sizeof(tuner_esc));

    int pos = snprintf(buf, buf_sz,
        "{\"ok\":true,"
        "\"device_index\":%d,\"device_count\":%d,"
        "\"device_name\":\"%s\","
        "\"manufacturer\":\"%s\",\"product\":\"%s\",\"serial\":\"%s\","
        "\"tuner\":\"%s\","
        "\"sample_rate_set\":%s,\"center_freq_set\":%s,\"gain_mode_set\":%s,"
        "\"samples_ok\":%s,\"samples_read\":%d,"
        "\"num_gains\":%d,\"gains\":[",
        dev_index, dev_count,
        name_esc,
        mfg_esc, prod_esc, ser_esc,
        tuner_esc,
        sr_ok == 0 ? "true" : "false",
        freq_ok == 0 ? "true" : "false",
        gain_ok == 0 ? "true" : "false",
        samples_ok ? "true" : "false", samples_read,
        num_gains);

    for (int i = 0; i < num_gains; i++) {
        pos += snprintf(buf + pos, buf_sz - (size_t)pos,
                        "%s%.1f", i > 0 ? "," : "", gains[i] / 10.0);
    }
    pos += snprintf(buf + pos, buf_sz - (size_t)pos, "]}");

    int ret = send_json(conn, 200, buf);
    free(buf);
    return ret;
#else
    return send_json(conn, 200,
        "{\"ok\":false,\"error\":\"RTL-SDR support not compiled in. Rebuild with RTLSDR=1.\","
        "\"step\":\"compile\",\"device_count\":0}");
#endif
}

/* ---- Bluetooth API ---- */

static int api_bt_status(struct MHD_Connection *conn)
{
    bt_adapter_status_t st;
    if (bt_get_status(&st) != 0) {
#ifdef USE_BT
        return send_json(conn, 200,
            "{\"available\":false,\"error\":\"No Bluetooth adapter found\"}");
#else
        return send_json(conn, 200,
            "{\"available\":false,\"compiled\":false,"
            "\"error\":\"Bluetooth support not compiled in. Rebuild with BT=1.\"}");
#endif
    }

    char name_esc[128], mac_esc[32];
    json_escape(st.adapter_name, name_esc, sizeof(name_esc));
    json_escape(st.adapter_mac, mac_esc, sizeof(mac_esc));

    char resp[512];
    snprintf(resp, sizeof(resp),
             "{\"available\":true,\"compiled\":true,"
             "\"powered\":%s,\"discovering\":%s,"
             "\"name\":\"%s\",\"mac\":\"%s\"}",
             st.powered ? "true" : "false",
             st.discovering ? "true" : "false",
             name_esc, mac_esc);
    return send_json(conn, 200, resp);
}

static int api_bt_power(struct MHD_Connection *conn, const char *body)
{
    bool on = true;
    json_get_bool(body, "on", &on);
    if (bt_set_power(on) != 0)
        return send_json_error(conn, 500, "Failed to change Bluetooth power");
    return send_json(conn, 200, "{\"ok\":true}");
}

static int api_bt_scan(struct MHD_Connection *conn, const char *body)
{
    int duration = 5;
    json_get_int(body, "duration", &duration);
    if (duration < 1) duration = 1;
    if (duration > 30) duration = 30;

    /* Ensure adapter is powered on first */
    bt_set_power(true);

    if (bt_scan(duration) != 0)
        return send_json_error(conn, 500, "Bluetooth scan failed");

    /* Return device list after scan */
    bt_device_list_t list;
    if (bt_list_devices(&list) != 0)
        return send_json_error(conn, 500, "Failed to list devices after scan");

    size_t buf_sz = 256 + (size_t)list.count * 384;
    char *buf = malloc(buf_sz);
    if (!buf) return send_json_error(conn, 500, "Out of memory");

    int pos = snprintf(buf, buf_sz, "{\"ok\":true,\"devices\":[");
    for (int i = 0; i < list.count; i++) {
        bt_device_t *d = &list.devices[i];
        char n_esc[256], icon_esc[64];
        json_escape(d->name, n_esc, sizeof(n_esc));
        json_escape(d->icon, icon_esc, sizeof(icon_esc));
        pos += snprintf(buf + pos, buf_sz - (size_t)pos,
                        "%s{\"mac\":\"%s\",\"name\":\"%s\","
                        "\"paired\":%s,\"connected\":%s,"
                        "\"trusted\":%s,\"icon\":\"%s\"}",
                        i > 0 ? "," : "",
                        d->mac, n_esc,
                        d->paired ? "true" : "false",
                        d->connected ? "true" : "false",
                        d->trusted ? "true" : "false",
                        icon_esc);
    }
    pos += snprintf(buf + pos, buf_sz - (size_t)pos, "]}");

    int ret = send_json(conn, 200, buf);
    free(buf);
    return ret;
}

static int api_bt_devices(struct MHD_Connection *conn)
{
    bt_device_list_t list;
    if (bt_list_devices(&list) != 0)
        return send_json_error(conn, 500, "Failed to list Bluetooth devices");

    size_t buf_sz = 256 + (size_t)list.count * 384;
    char *buf = malloc(buf_sz);
    if (!buf) return send_json_error(conn, 500, "Out of memory");

    int pos = snprintf(buf, buf_sz, "{\"devices\":[");
    for (int i = 0; i < list.count; i++) {
        bt_device_t *d = &list.devices[i];
        char n_esc[256], icon_esc[64];
        json_escape(d->name, n_esc, sizeof(n_esc));
        json_escape(d->icon, icon_esc, sizeof(icon_esc));
        pos += snprintf(buf + pos, buf_sz - (size_t)pos,
                        "%s{\"mac\":\"%s\",\"name\":\"%s\","
                        "\"paired\":%s,\"connected\":%s,"
                        "\"trusted\":%s,\"icon\":\"%s\"}",
                        i > 0 ? "," : "",
                        d->mac, n_esc,
                        d->paired ? "true" : "false",
                        d->connected ? "true" : "false",
                        d->trusted ? "true" : "false",
                        icon_esc);
    }
    pos += snprintf(buf + pos, buf_sz - (size_t)pos, "]}");

    int ret = send_json(conn, 200, buf);
    free(buf);
    return ret;
}

static int api_bt_pair(struct MHD_Connection *conn, const char *body)
{
    char mac[BT_MAC_LEN] = {0};
    json_get_str(body, "mac", mac, sizeof(mac));
    if (mac[0] == '\0')
        return send_json_error(conn, 400, "Missing 'mac' parameter");
    if (bt_pair(mac) != 0)
        return send_json_error(conn, 500, "Pairing failed");
    bt_trust(mac);
    return send_json(conn, 200, "{\"ok\":true}");
}

static int api_bt_connect(struct MHD_Connection *conn, const char *body)
{
    char mac[BT_MAC_LEN] = {0};
    json_get_str(body, "mac", mac, sizeof(mac));
    if (mac[0] == '\0')
        return send_json_error(conn, 400, "Missing 'mac' parameter");
    if (bt_connect(mac) != 0)
        return send_json_error(conn, 500, "Connection failed");
    return send_json(conn, 200, "{\"ok\":true}");
}

static int api_bt_disconnect(struct MHD_Connection *conn, const char *body)
{
    char mac[BT_MAC_LEN] = {0};
    json_get_str(body, "mac", mac, sizeof(mac));
    if (mac[0] == '\0')
        return send_json_error(conn, 400, "Missing 'mac' parameter");
    if (bt_disconnect(mac) != 0)
        return send_json_error(conn, 500, "Disconnect failed");
    return send_json(conn, 200, "{\"ok\":true}");
}

static int api_bt_remove(struct MHD_Connection *conn, const char *body)
{
    char mac[BT_MAC_LEN] = {0};
    json_get_str(body, "mac", mac, sizeof(mac));
    if (mac[0] == '\0')
        return send_json_error(conn, 400, "Missing 'mac' parameter");
    if (bt_remove(mac) != 0)
        return send_json_error(conn, 500, "Remove failed");
    return send_json(conn, 200, "{\"ok\":true}");
}

static int api_bt_volume_get(struct MHD_Connection *conn)
{
    int vol = 0;
    if (bt_get_volume(&vol) != 0)
        return send_json_error(conn, 500, "Could not read volume");
    char resp[64];
    snprintf(resp, sizeof(resp), "{\"volume\":%d}", vol);
    return send_json(conn, 200, resp);
}

static int api_bt_volume_set(struct MHD_Connection *conn, const char *body)
{
    int vol = 50;
    json_get_int(body, "volume", &vol);
    if (bt_set_volume(vol) != 0)
        return send_json_error(conn, 500, "Could not set volume");
    char resp[64];
    snprintf(resp, sizeof(resp), "{\"ok\":true,\"volume\":%d}", vol);
    return send_json(conn, 200, resp);
}

static int api_bt_test(struct MHD_Connection *conn)
{
    if (bt_test_audio() != 0)
        return send_json_error(conn, 500, "Could not play test tone");
    return send_json(conn, 200, "{\"ok\":true}");
}

/* ---- Request Handling ---- */

/* Per-connection state for POST body accumulation */
typedef struct {
    char *post_data;
    size_t post_size;
    size_t post_capacity;
} conn_info_t;

static enum MHD_Result handle_request(void *cls, struct MHD_Connection *connection,
                                      const char *url, const char *method,
                                      const char *version,
                                      const char *upload_data, size_t *upload_data_size,
                                      void **con_cls)
{
    (void)version;
    web_server_t *ws = (web_server_t *)cls;

    /* Handle CORS preflight */
    if (strcmp(method, "OPTIONS") == 0) {
        struct MHD_Response *resp = MHD_create_response_from_buffer(0, NULL, MHD_RESPMEM_PERSISTENT);
        MHD_add_response_header(resp, "Access-Control-Allow-Origin", "*");
        MHD_add_response_header(resp, "Access-Control-Allow-Methods", "GET, POST, OPTIONS");
        MHD_add_response_header(resp, "Access-Control-Allow-Headers", "Content-Type");
        int ret = MHD_queue_response(connection, 204, resp);
        MHD_destroy_response(resp);
        return ret;
    }

    /* First call for this connection: allocate state */
    if (*con_cls == NULL) {
        conn_info_t *ci = calloc(1, sizeof(conn_info_t));
        if (!ci) return MHD_NO;
        ci->post_capacity = 65536;
        ci->post_data = malloc(ci->post_capacity);
        if (!ci->post_data) { free(ci); return MHD_NO; }
        ci->post_data[0] = '\0';
        *con_cls = ci;
        return MHD_YES;
    }

    conn_info_t *ci = (conn_info_t *)*con_cls;

    /* Accumulate POST body */
    if (*upload_data_size > 0) {
        if (ci->post_size + *upload_data_size < ci->post_capacity) {
            memcpy(ci->post_data + ci->post_size, upload_data, *upload_data_size);
            ci->post_size += *upload_data_size;
            ci->post_data[ci->post_size] = '\0';
        }
        *upload_data_size = 0;
        return MHD_YES;
    }

    /* All data received — route the request */
    int ret;

    /* API routes */
    if (strncmp(url, "/api/", 5) == 0) {
        const char *api_path = url + 5;

        if (strcmp(api_path, "rr/login") == 0 && strcmp(method, "POST") == 0)
            ret = api_rr_login(connection, ws, ci->post_data);
        else if (strcmp(api_path, "rr/logout") == 0 && strcmp(method, "POST") == 0)
            ret = api_rr_logout(connection, ws);
        else if (strncmp(api_path, "rr/zip", 6) == 0 && strcmp(method, "GET") == 0)
            ret = api_rr_zip(connection, ws);
        else if (strncmp(api_path, "rr/systems", 10) == 0 && strcmp(method, "GET") == 0)
            ret = api_rr_systems(connection, ws);
        else if (strncmp(api_path, "rr/talkgroups", 13) == 0 && strcmp(method, "GET") == 0)
            ret = api_rr_talkgroups(connection, ws);
        else if (strncmp(api_path, "rr/sites", 8) == 0 && strcmp(method, "GET") == 0)
            ret = api_rr_sites(connection, ws);
        else if (strcmp(api_path, "decoder/start") == 0 && strcmp(method, "POST") == 0)
            ret = api_decoder_start(connection, ws, ci->post_data);
        else if (strcmp(api_path, "decoder/stop") == 0 && strcmp(method, "POST") == 0)
            ret = api_decoder_stop(connection, ws);
        else if (strncmp(api_path, "decoder/status", 14) == 0 && strcmp(method, "GET") == 0)
            ret = api_decoder_status(connection, ws);
        else if (strcmp(api_path, "decoder/spectrum") == 0 && strcmp(method, "GET") == 0)
            ret = api_decoder_spectrum(connection, ws);
        else if (strcmp(api_path, "waterfall/data") == 0 && strcmp(method, "GET") == 0)
            ret = api_waterfall_data(connection, ws);
        else if (strcmp(api_path, "waterfall/toggle") == 0 && strcmp(method, "POST") == 0)
            ret = api_waterfall_toggle(connection, ws);
        else if (strncmp(api_path, "rtlsdr/devices", 14) == 0 && strcmp(method, "GET") == 0)
            ret = api_rtlsdr_devices(connection);
        else if (strcmp(api_path, "rtlsdr/test") == 0 && strcmp(method, "POST") == 0)
            ret = api_rtlsdr_test(connection, ci->post_data);
        /* Bluetooth API */
        else if (strcmp(api_path, "bt/status") == 0 && strcmp(method, "GET") == 0)
            ret = api_bt_status(connection);
        else if (strcmp(api_path, "bt/power") == 0 && strcmp(method, "POST") == 0)
            ret = api_bt_power(connection, ci->post_data);
        else if (strcmp(api_path, "bt/scan") == 0 && strcmp(method, "POST") == 0)
            ret = api_bt_scan(connection, ci->post_data);
        else if (strcmp(api_path, "bt/devices") == 0 && strcmp(method, "GET") == 0)
            ret = api_bt_devices(connection);
        else if (strcmp(api_path, "bt/pair") == 0 && strcmp(method, "POST") == 0)
            ret = api_bt_pair(connection, ci->post_data);
        else if (strcmp(api_path, "bt/connect") == 0 && strcmp(method, "POST") == 0)
            ret = api_bt_connect(connection, ci->post_data);
        else if (strcmp(api_path, "bt/disconnect") == 0 && strcmp(method, "POST") == 0)
            ret = api_bt_disconnect(connection, ci->post_data);
        else if (strcmp(api_path, "bt/remove") == 0 && strcmp(method, "POST") == 0)
            ret = api_bt_remove(connection, ci->post_data);
        else if (strcmp(api_path, "bt/volume") == 0 && strcmp(method, "GET") == 0)
            ret = api_bt_volume_get(connection);
        else if (strcmp(api_path, "bt/volume") == 0 && strcmp(method, "POST") == 0)
            ret = api_bt_volume_set(connection, ci->post_data);
        else if (strcmp(api_path, "bt/test") == 0 && strcmp(method, "POST") == 0)
            ret = api_bt_test(connection);
        else
            ret = send_json_error(connection, 404, "Unknown API endpoint");
    }
    /* Static files */
    else {
        ret = serve_file(connection, ws, url);
    }

    /* Clean up connection state */
    free(ci->post_data);
    free(ci);
    *con_cls = NULL;

    return ret;
}

/* ---- Public API ---- */

void web_init(web_server_t *ws)
{
    memset(ws, 0, sizeof(*ws));
    ws->port = WEB_DEFAULT_PORT;
    ws->decoder_pid = -1;
    ws->decoder_pipe_fd = -1;
    ws->wf_enabled = true;  /* waterfall on by default */
    strncpy(ws->www_dir, "./www", sizeof(ws->www_dir) - 1);
}

int web_start(web_server_t *ws, int port, const char *www_dir)
{
    if (port > 0) ws->port = port;
    if (www_dir && www_dir[0]) strncpy(ws->www_dir, www_dir, sizeof(ws->www_dir) - 1);

    /* Verify www directory exists */
    if (access(ws->www_dir, R_OK) != 0) {
        fprintf(stderr, "Web: Cannot access www directory: %s\n", ws->www_dir);
        fprintf(stderr, "Web: Make sure the 'www/' folder is in the working directory.\n");
        return -1;
    }

    ws->daemon = MHD_start_daemon(
        MHD_USE_INTERNAL_POLLING_THREAD | MHD_USE_AUTO,
        (uint16_t)ws->port,
        NULL, NULL,                         /* accept policy */
        &handle_request, ws,                /* request handler */
        MHD_OPTION_END);

    if (!ws->daemon) {
        fprintf(stderr, "Web: Failed to start HTTP server on port %d\n", ws->port);
        return -1;
    }

    printf("Web interface started at http://0.0.0.0:%d/\n", ws->port);
    printf("Open a browser to http://<pi-ip>:%d/ to access the control panel.\n", ws->port);
    return 0;
}

void web_stop(web_server_t *ws)
{
    if (ws->decoder_running)
        stop_decoder(ws);

    if (ws->daemon) {
        MHD_stop_daemon((struct MHD_Daemon *)ws->daemon);
        ws->daemon = NULL;
    }
    printf("Web interface stopped.\n");
}

void web_run(web_server_t *ws)
{
    printf("Press Ctrl+C to stop.\n\n");
    while (g_running) {
        sleep(1);
    }
    web_stop(ws);
}

#else /* !USE_WEB */

/* Stub implementations when libmicrohttpd is not available */

void web_init(web_server_t *ws) { memset(ws, 0, sizeof(*ws)); }

int web_start(web_server_t *ws, int port, const char *www_dir)
{
    (void)ws; (void)port; (void)www_dir;
    fprintf(stderr, "Web interface not available. Rebuild with WEB=1\n");
    return -1;
}

void web_stop(web_server_t *ws) { (void)ws; }
void web_run(web_server_t *ws) { (void)ws; }

#endif /* USE_WEB */
