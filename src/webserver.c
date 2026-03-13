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
    char buf[WEB_LOG_LINE_LEN];
    FILE *fp = fdopen(ws->decoder_pipe_fd, "r");
    if (!fp) return NULL;

    while (fgets(buf, sizeof(buf), fp)) {
        /* Strip trailing newline */
        size_t len = strlen(buf);
        while (len > 0 && (buf[len - 1] == '\n' || buf[len - 1] == '\r'))
            buf[--len] = '\0';
        if (len > 0) {
            log_add(ws, buf);
            parse_log_line(ws, buf);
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

    argv[argc++] = exe_path;
    argv[argc++] = "--trunk";
    argv[argc++] = "--control-freq";
    argv[argc++] = freq_str;

    if (device > 0) {
        snprintf(dev_str, sizeof(dev_str), "%d", device);
        /* RTL-SDR device handled via config, skip for now */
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

    char resp[sizeof(log_json) + 256];
    snprintf(resp, sizeof(resp),
             "{\"running\":%s,\"active_tg\":%u,\"active_freq\":%u,\"log\":%s}",
             ws->decoder_running ? "true" : "false",
             ws->active_tg, ws->active_freq, log_json);
    return send_json(conn, 200, resp);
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
