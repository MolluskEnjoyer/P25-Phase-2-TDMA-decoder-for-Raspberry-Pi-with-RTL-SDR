/*
 * radioreference.c - RadioReference.com SOAP API Client
 *
 * Uses libcurl for HTTP POST and simple string-based XML parsing.
 * Build with -DUSE_CURL and link with -lcurl to enable.
 */

#include "radioreference.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <ctype.h>

#ifdef USE_CURL
#include <curl/curl.h>

/* ---- SOAP envelope templates ---- */

/*
 * Bare SOAP envelope matching SDRTrunk's Jackson XmlMapper output exactly.
 * SDRTrunk (DSheirer/radio-reference-api) uses:
 *   <Envelope><Header/><Body><methodName>...</methodName></Body></Envelope>
 * with NO SOAP namespace prefixes, NO xsi:type attributes.
 * This bare format is confirmed working with the RadioReference PHP SoapServer.
 */
#define SOAP_HEADER \
    "<Envelope><Header/><Body>"

#define SOAP_FOOTER \
    "</Body></Envelope>"

/*
 * Auth block — uses %s for pre-escaped username and password.
 * Callers MUST xml_escape credentials before snprintf'ing into this.
 */
#define SOAP_AUTH \
    "<authInfo>" \
    "<appKey>" RR_APP_KEY "</appKey>" \
    "<username>%s</username>" \
    "<password>%s</password>" \
    "<version>" RR_API_VERSION "</version>" \
    "<style>doc</style>" \
    "</authInfo>"

/* Maximum SOAP request/response sizes */
#define MAX_REQUEST_SIZE    8192
#define MAX_RESPONSE_SIZE   (2 * 1024 * 1024)  /* 2 MB for large talkgroup lists */

/* ---- curl write callback ---- */

typedef struct {
    char *data;
    size_t size;
    size_t capacity;
} response_buf_t;

static size_t write_callback(void *contents, size_t size, size_t nmemb, void *userp)
{
    size_t realsize = size * nmemb;
    response_buf_t *buf = (response_buf_t *)userp;

    if (buf->size + realsize >= buf->capacity)
        return 0;  /* overflow protection */

    memcpy(buf->data + buf->size, contents, realsize);
    buf->size += realsize;
    buf->data[buf->size] = '\0';
    return realsize;
}

/* ---- Simple XML helpers ---- */

/* Extract text content between <tag>...</tag>, returns pointer into src or NULL */
static const char *xml_find_tag(const char *xml, const char *tag, char *out, size_t out_size)
{
    char open_tag[128], close_tag[128];
    snprintf(open_tag, sizeof(open_tag), "<%s>", tag);
    snprintf(close_tag, sizeof(close_tag), "</%s>", tag);

    const char *start = strstr(xml, open_tag);
    if (!start) return NULL;
    start += strlen(open_tag);

    const char *end = strstr(start, close_tag);
    if (!end) return NULL;

    size_t len = (size_t)(end - start);
    if (len >= out_size) len = out_size - 1;
    memcpy(out, start, len);
    out[len] = '\0';

    return end + strlen(close_tag);
}

/* Decode basic XML entities */
static void xml_decode_entities(char *s)
{
    char *r = s, *w = s;
    while (*r) {
        if (*r == '&') {
            if (strncmp(r, "&amp;", 5) == 0) { *w++ = '&'; r += 5; }
            else if (strncmp(r, "&lt;", 4) == 0) { *w++ = '<'; r += 4; }
            else if (strncmp(r, "&gt;", 4) == 0) { *w++ = '>'; r += 4; }
            else if (strncmp(r, "&quot;", 6) == 0) { *w++ = '"'; r += 6; }
            else if (strncmp(r, "&apos;", 6) == 0) { *w++ = '\''; r += 6; }
            else { *w++ = *r++; }
        } else {
            *w++ = *r++;
        }
    }
    *w = '\0';
}

/* Encode XML special characters — MUST be used before inserting user strings
 * (username, password) into SOAP XML to prevent broken XML and injection. */
static void xml_escape_string(const char *src, char *dst, size_t dst_size)
{
    size_t i = 0;
    while (*src && i < dst_size - 6) {  /* worst case: &quot; = 6 chars */
        switch (*src) {
            case '&':  memcpy(dst + i, "&amp;", 5);  i += 5; break;
            case '<':  memcpy(dst + i, "&lt;", 4);   i += 4; break;
            case '>':  memcpy(dst + i, "&gt;", 4);   i += 4; break;
            case '"':  memcpy(dst + i, "&quot;", 6);  i += 6; break;
            case '\'': memcpy(dst + i, "&apos;", 6);  i += 6; break;
            default:   dst[i++] = *src; break;
        }
        src++;
    }
    dst[i] = '\0';
}

/* Find next occurrence of an XML element block, return pointer past the close tag */
static const char *xml_next_element(const char *xml, const char *tag)
{
    char open_tag[128];
    snprintf(open_tag, sizeof(open_tag), "<%s", tag);
    return strstr(xml, open_tag);
}

/* ---- SOAP request execution ---- */

static int soap_request(const char *body, const char *method_name, response_buf_t *resp)
{
    CURL *curl = curl_easy_init();
    if (!curl) {
        fprintf(stderr, "RadioReference: Failed to init curl\n");
        return -1;
    }

    /* Debug: log the outbound SOAP XML (mask password) */
    fprintf(stderr, "RadioReference: >>> %s request (%zu bytes)\n",
            method_name, strlen(body));
    /* Print body but mask password value for security */
    {
        const char *pw_start = strstr(body, "<password");
        const char *pw_end = pw_start ? strstr(pw_start, "</password>") : NULL;
        if (pw_start && pw_end) {
            fprintf(stderr, "RadioReference: >>> %.200s...<password>****</password>...%s\n",
                    body, pw_end + 11);
        } else {
            fprintf(stderr, "RadioReference: >>> %.500s\n", body);
        }
    }

    struct curl_slist *headers = NULL;
    headers = curl_slist_append(headers, "Content-Type: text/xml;charset=UTF-8");

    /* SOAPAction header - required for this server */
    char soap_action_hdr[256];
    snprintf(soap_action_hdr, sizeof(soap_action_hdr),
             "SOAPAction: \"http://api.radioreference.com/soap2#%s\"", method_name);
    headers = curl_slist_append(headers, soap_action_hdr);

    curl_easy_setopt(curl, CURLOPT_URL, RR_API_URL);
    curl_easy_setopt(curl, CURLOPT_POSTFIELDS, body);
    curl_easy_setopt(curl, CURLOPT_HTTPHEADER, headers);
    curl_easy_setopt(curl, CURLOPT_WRITEFUNCTION, write_callback);
    curl_easy_setopt(curl, CURLOPT_WRITEDATA, resp);
    curl_easy_setopt(curl, CURLOPT_TIMEOUT, 30L);
    curl_easy_setopt(curl, CURLOPT_USERAGENT, "io.github.dsheirer.rrapi");
    curl_easy_setopt(curl, CURLOPT_FOLLOWLOCATION, 1L);   /* follow HTTP redirects */
    curl_easy_setopt(curl, CURLOPT_SSL_VERIFYPEER, 0L);   /* Pi may lack CA bundle */
    curl_easy_setopt(curl, CURLOPT_SSL_VERIFYHOST, 0L);

    CURLcode res = curl_easy_perform(curl);

    long http_code = 0;
    curl_easy_getinfo(curl, CURLINFO_RESPONSE_CODE, &http_code);

    curl_slist_free_all(headers);
    curl_easy_cleanup(curl);

    if (res != CURLE_OK) {
        fprintf(stderr, "RadioReference: HTTP request failed (%s): %s\n",
                method_name, curl_easy_strerror(res));
        return -1;
    }

    fprintf(stderr, "RadioReference: <<< %s HTTP %ld (%zu bytes)\n",
            method_name, http_code, resp->size);

    if (http_code != 200) {
        fprintf(stderr, "RadioReference: HTTP %ld for %s\n", http_code, method_name);
        fprintf(stderr, "RadioReference: Response: %.800s\n", resp->data);
        return -1;
    }

    /* Check for SOAP fault */
    if (strstr(resp->data, "Fault") || strstr(resp->data, "faultstring")) {
        char faultstr[512] = {0};
        xml_find_tag(resp->data, "faultstring", faultstr, sizeof(faultstr));
        if (faultstr[0])
            fprintf(stderr, "RadioReference: API fault (%s): %s\n", method_name, faultstr);
        else
            fprintf(stderr, "RadioReference: Unknown SOAP fault for %s\n", method_name);
        fprintf(stderr, "RadioReference: Response: %.800s\n", resp->data);
        return -2;
    }

    return 0;
}

static char *build_soap(const char *method_body)
{
    size_t len = strlen(SOAP_HEADER) + strlen(method_body) + strlen(SOAP_FOOTER) + 1;
    char *buf = malloc(len);
    if (!buf) return NULL;
    snprintf(buf, len, "%s%s%s", SOAP_HEADER, method_body, SOAP_FOOTER);
    return buf;
}

/* ---- Public API implementation ---- */

int rr_login_ex(const rr_credentials_t *creds, char *expires_out, size_t expires_sz)
{
    char esc_user[256], esc_pass[256];
    xml_escape_string(creds->username, esc_user, sizeof(esc_user));
    xml_escape_string(creds->password, esc_pass, sizeof(esc_pass));

    char method[MAX_REQUEST_SIZE];
    snprintf(method, sizeof(method),
             "<getUserData>" SOAP_AUTH "</getUserData>",
             esc_user, esc_pass);

    char *envelope = build_soap(method);
    if (!envelope) return -1;

    response_buf_t resp;
    resp.data = malloc(MAX_RESPONSE_SIZE);
    resp.size = 0;
    resp.capacity = MAX_RESPONSE_SIZE;
    if (!resp.data) { free(envelope); return -1; }

    int rc = soap_request(envelope, "getUserData", &resp);
    free(envelope);

    if (rc == 0) {
        char username[128] = {0};
        char expdate[64] = {0};
        xml_find_tag(resp.data, "username", username, sizeof(username));
        xml_find_tag(resp.data, "subExpireDate", expdate, sizeof(expdate));

        if (username[0]) {
            printf("RadioReference: Logged in as: %s\n", username);
            if (expdate[0])
                printf("RadioReference: Premium expires: %s\n", expdate);
            if (expires_out && expires_sz > 0)
                strncpy(expires_out, expdate, expires_sz - 1);
        } else {
            fprintf(stderr, "RadioReference: Login failed or no premium access\n");
            fprintf(stderr, "RadioReference: Response (first 500 chars): %.500s\n",
                    resp.data);
            rc = -1;
        }
    }

    free(resp.data);
    return rc;
}

int rr_login(const rr_credentials_t *creds)
{
    return rr_login_ex(creds, NULL, 0);
}

int rr_get_county_systems(const rr_credentials_t *creds, int county_id,
                          rr_system_list_t *out)
{
    memset(out, 0, sizeof(*out));

    char esc_user[256], esc_pass[256];
    xml_escape_string(creds->username, esc_user, sizeof(esc_user));
    xml_escape_string(creds->password, esc_pass, sizeof(esc_pass));

    /* Step 1: Call getCountyInfo to get nested category/subcategory/sid structure */
    char method[MAX_REQUEST_SIZE];
    snprintf(method, sizeof(method),
             "<getCountyInfo>"
             "<ctid>%d</ctid>"
             SOAP_AUTH
             "</getCountyInfo>",
             county_id, esc_user, esc_pass);

    char *envelope = build_soap(method);
    if (!envelope) return -1;

    response_buf_t resp;
    resp.data = malloc(MAX_RESPONSE_SIZE);
    resp.size = 0;
    resp.capacity = MAX_RESPONSE_SIZE;
    if (!resp.data) { free(envelope); return -1; }

    int rc = soap_request(envelope, "getCountyInfo", &resp);
    free(envelope);

    if (rc != 0) { free(resp.data); return rc; }

    /* Step 2: Extract unique <sid> values from nested response.
     * The getCountyInfo response nests sids inside:
     *   <cats><item><subcats><item><sids><item><sid>NNN</sid></item></sids>
     * We scan for all <sid>NNN</sid> occurrences and deduplicate. */
    int unique_sids[RR_MAX_SYSTEMS];
    int num_unique = 0;
    const char *pos = resp.data;
    char val[256];

    while (num_unique < RR_MAX_SYSTEMS) {
        const char *sid_open = strstr(pos, "<sid>");
        if (!sid_open) break;
        sid_open += 5; /* skip "<sid>" (5 chars) */

        const char *sid_close = strstr(sid_open, "</sid>");
        if (!sid_close) break;

        size_t slen = (size_t)(sid_close - sid_open);
        if (slen > 0 && slen < sizeof(val)) {
            memcpy(val, sid_open, slen);
            val[slen] = '\0';
            int sid_val = atoi(val);

            if (sid_val > 0) {
                /* Check for duplicates */
                int dup = 0;
                for (int i = 0; i < num_unique; i++) {
                    if (unique_sids[i] == sid_val) { dup = 1; break; }
                }
                if (!dup) {
                    unique_sids[num_unique++] = sid_val;
                }
            }
        }
        pos = sid_close + 6; /* skip "</sid>" */
    }

    free(resp.data);

    fprintf(stderr, "RadioReference: Found %d unique system(s) in county %d\n",
            num_unique, county_id);

    /* Step 3: For each unique sid, call getTrsDetails to get system name */
    for (int i = 0; i < num_unique && out->num_systems < RR_MAX_SYSTEMS; i++) {
        rr_system_t *sys = &out->systems[out->num_systems];
        memset(sys, 0, sizeof(*sys));
        sys->system_id = unique_sids[i];

        snprintf(method, sizeof(method),
                 "<getTrsDetails>"
                 "<sid>%d</sid>"
                 SOAP_AUTH
                 "</getTrsDetails>",
                 unique_sids[i], esc_user, esc_pass);

        char *detail_env = build_soap(method);
        if (!detail_env) {
            /* Still add the system with just the ID */
            snprintf(sys->name, sizeof(sys->name), "System %d", unique_sids[i]);
            out->num_systems++;
            continue;
        }

        response_buf_t dresp;
        dresp.data = malloc(MAX_RESPONSE_SIZE);
        dresp.size = 0;
        dresp.capacity = MAX_RESPONSE_SIZE;
        if (!dresp.data) {
            free(detail_env);
            snprintf(sys->name, sizeof(sys->name), "System %d", unique_sids[i]);
            out->num_systems++;
            continue;
        }

        rc = soap_request(detail_env, "getTrsDetails", &dresp);
        free(detail_env);

        if (rc == 0) {
            /* Parse system name from getTrsDetails response */
            if (xml_find_tag(dresp.data, "sName", val, sizeof(val))) {
                strncpy(sys->name, val, sizeof(sys->name) - 1);
                sys->name[sizeof(sys->name) - 1] = '\0';
                xml_decode_entities(sys->name);
            } else {
                snprintf(sys->name, sizeof(sys->name), "System %d", unique_sids[i]);
            }

            /* Parse P25 WACN and system ID from <sysid> block */
            if (xml_find_tag(dresp.data, "wacn", val, sizeof(val)))
                sys->wacn = (int)strtol(val, NULL, 16);
            /* The nested <sysid> inside getTrsDetails is the hex P25 sysid */
            {
                const char *sysid_block = strstr(dresp.data, "<sysid>");
                /* Skip outer <sysid> that contains <item> children */
                const char *inner = sysid_block ? strstr(sysid_block + 7, "<sysid>") : NULL;
                if (inner) {
                    inner += 7;
                    const char *end = strstr(inner, "</sysid>");
                    if (end) {
                        size_t l = (size_t)(end - inner);
                        if (l < sizeof(val)) {
                            memcpy(val, inner, l);
                            val[l] = '\0';
                            sys->system_num = (int)strtol(val, NULL, 16);
                        }
                    }
                }
            }
        } else {
            snprintf(sys->name, sizeof(sys->name), "System %d", unique_sids[i]);
        }

        free(dresp.data);
        out->num_systems++;
    }

    return 0;
}

int rr_get_talkgroups(const rr_credentials_t *creds, int system_id,
                      rr_talkgroup_list_t *out)
{
    memset(out, 0, sizeof(*out));

    char esc_user[256], esc_pass[256];
    xml_escape_string(creds->username, esc_user, sizeof(esc_user));
    xml_escape_string(creds->password, esc_pass, sizeof(esc_pass));

    char method[MAX_REQUEST_SIZE];
    snprintf(method, sizeof(method),
             "<getTrsTalkgroups>"
             "<sid>%d</sid>"
             "<tgCid>0</tgCid>"
             "<tgTag>0</tgTag>"
             "<tgDec>0</tgDec>"
             SOAP_AUTH
             "</getTrsTalkgroups>",
             system_id, esc_user, esc_pass);

    char *envelope = build_soap(method);
    if (!envelope) return -1;

    response_buf_t resp;
    resp.data = malloc(MAX_RESPONSE_SIZE);
    resp.size = 0;
    resp.capacity = MAX_RESPONSE_SIZE;
    if (!resp.data) { free(envelope); return -1; }

    int rc = soap_request(envelope, "getTrsTalkgroups", &resp);
    free(envelope);

    if (rc != 0) { free(resp.data); return rc; }

    /* Parse talkgroup entries */
    const char *pos = resp.data;
    while (out->num_talkgroups < RR_MAX_TALKGROUPS) {
        pos = xml_next_element(pos, "tgDec");
        if (!pos) break;

        rr_talkgroup_t *tg = &out->talkgroups[out->num_talkgroups];
        char val[256];

        if (xml_find_tag(pos, "tgId", val, sizeof(val)))
            tg->tg_id = atoi(val);
        if (xml_find_tag(pos, "tgDec", val, sizeof(val)))
            tg->tg_dec = atoi(val);
        if (xml_find_tag(pos, "tgAlpha", val, sizeof(val))) {
            strncpy(tg->alpha_tag, val, sizeof(tg->alpha_tag) - 1);
            xml_decode_entities(tg->alpha_tag);
        }
        if (xml_find_tag(pos, "tgDescr", val, sizeof(val))) {
            strncpy(tg->description, val, sizeof(tg->description) - 1);
            xml_decode_entities(tg->description);
        }
        if (xml_find_tag(pos, "tgMode", val, sizeof(val))) {
            switch (val[0]) {
                case 'A': tg->mode = RR_MODE_ANALOG; break;
                case 'D': tg->mode = RR_MODE_DIGITAL; break;
                case 'M': tg->mode = RR_MODE_MIXED; break;
                case 'T': tg->mode = RR_MODE_TDMA; break;
                default:  tg->mode = RR_MODE_UNKNOWN; break;
            }
        }
        if (xml_find_tag(pos, "enc", val, sizeof(val)))
            tg->encryption = atoi(val);
        if (xml_find_tag(pos, "tgCid", val, sizeof(val)))
            tg->category_id = atoi(val);
        if (xml_find_tag(pos, "tagDescr", val, sizeof(val))) {
            strncpy(tg->tag, val, sizeof(tg->tag) - 1);
            xml_decode_entities(tg->tag);
        }

        if (tg->tg_dec > 0)
            out->num_talkgroups++;

        /* Advance to next talkgroup block */
        const char *next = strstr(pos + 1, "<tgDec");
        if (!next) break;
        pos = next;
    }

    free(resp.data);
    return 0;
}

int rr_get_sites(const rr_credentials_t *creds, int system_id,
                 rr_site_list_t *out)
{
    memset(out, 0, sizeof(*out));

    char esc_user[256], esc_pass[256];
    xml_escape_string(creds->username, esc_user, sizeof(esc_user));
    xml_escape_string(creds->password, esc_pass, sizeof(esc_pass));

    char method[MAX_REQUEST_SIZE];
    snprintf(method, sizeof(method),
             "<getTrsSites>"
             "<sid>%d</sid>"
             SOAP_AUTH
             "</getTrsSites>",
             system_id, esc_user, esc_pass);

    char *envelope = build_soap(method);
    if (!envelope) return -1;

    response_buf_t resp;
    resp.data = malloc(MAX_RESPONSE_SIZE);
    resp.size = 0;
    resp.capacity = MAX_RESPONSE_SIZE;
    if (!resp.data) { free(envelope); return -1; }

    int rc = soap_request(envelope, "getTrsSites", &resp);
    free(envelope);

    if (rc != 0) { free(resp.data); return rc; }

    /* Parse site entries */
    const char *pos = resp.data;
    while (out->num_sites < RR_MAX_SITES) {
        pos = xml_next_element(pos, "siteId");
        if (!pos) break;

        rr_site_t *site = &out->sites[out->num_sites];
        char val[256];

        if (xml_find_tag(pos, "siteId", val, sizeof(val)))
            site->site_id = atoi(val);
        if (xml_find_tag(pos, "siteNumber", val, sizeof(val)))
            site->site_number = atoi(val);
        if (xml_find_tag(pos, "siteDescr", val, sizeof(val))) {
            strncpy(site->description, val, sizeof(site->description) - 1);
            xml_decode_entities(site->description);
        }
        if (xml_find_tag(pos, "siteRfss", val, sizeof(val)))
            site->rfss = atoi(val);

        /* Parse frequencies within this site */
        const char *freq_pos = pos;
        while (site->num_freqs < RR_MAX_FREQUENCIES) {
            freq_pos = xml_next_element(freq_pos, "freq");
            if (!freq_pos) break;

            /* Check we haven't gone past this site's block */
            const char *next_site = xml_next_element(pos + 1, "siteId");
            if (next_site && freq_pos > next_site) break;

            rr_frequency_t *f = &site->freqs[site->num_freqs];

            if (xml_find_tag(freq_pos, "freq", val, sizeof(val)))
                f->frequency = atof(val);
            if (xml_find_tag(freq_pos, "use", val, sizeof(val))) {
                f->type = val[0];
                f->is_control = (val[0] == 'd' || val[0] == 'a');
            }

            if (f->frequency > 0)
                site->num_freqs++;

            freq_pos = strstr(freq_pos + 1, "<freq");
            if (!freq_pos) break;
        }

        if (site->site_id > 0)
            out->num_sites++;

        const char *next = strstr(pos + 1, "<siteId");
        if (!next) break;
        pos = next;
    }

    free(resp.data);
    return 0;
}

int rr_get_zipinfo(const rr_credentials_t *creds, int zipcode,
                   rr_zipinfo_t *out)
{
    memset(out, 0, sizeof(*out));

    char esc_user[256], esc_pass[256];
    xml_escape_string(creds->username, esc_user, sizeof(esc_user));
    xml_escape_string(creds->password, esc_pass, sizeof(esc_pass));

    char method[MAX_REQUEST_SIZE];
    snprintf(method, sizeof(method),
             "<getZipcodeInfo>"
             "<zipcode>%d</zipcode>"
             SOAP_AUTH
             "</getZipcodeInfo>",
             zipcode, esc_user, esc_pass);

    char *envelope = build_soap(method);
    if (!envelope) return -1;

    response_buf_t resp;
    resp.data = malloc(MAX_RESPONSE_SIZE);
    resp.size = 0;
    resp.capacity = MAX_RESPONSE_SIZE;
    if (!resp.data) { free(envelope); return -1; }

    int rc = soap_request(envelope, "getZipcodeInfo", &resp);
    free(envelope);

    if (rc != 0) { free(resp.data); return rc; }

    char val[256];
    if (xml_find_tag(resp.data, "ctid", val, sizeof(val)))
        out->county_id = atoi(val);
    if (xml_find_tag(resp.data, "stid", val, sizeof(val)))
        out->state_id = atoi(val);
    /* getZipcodeInfo returns <city> (not county/state names).
     * Store city in county_name as the best available location label. */
    if (xml_find_tag(resp.data, "city", val, sizeof(val))) {
        strncpy(out->county_name, val, sizeof(out->county_name) - 1);
        out->county_name[sizeof(out->county_name) - 1] = '\0';
        xml_decode_entities(out->county_name);
    }
    if (xml_find_tag(resp.data, "lat", val, sizeof(val)))
        out->lat = (float)atof(val);
    if (xml_find_tag(resp.data, "lon", val, sizeof(val)))
        out->lon = (float)atof(val);

    free(resp.data);
    return 0;
}

/* ---- Display Helpers ---- */

void rr_print_talkgroups(const rr_talkgroup_list_t *list, bool show_encrypted)
{
    printf("\n%-8s %-4s %-3s %-20s %-40s %s\n",
           "TG ID", "Mode", "Enc", "Alpha Tag", "Description", "Tag");
    printf("-------- ---- --- -------------------- "
           "---------------------------------------- ----------------\n");

    int shown = 0;
    for (int i = 0; i < list->num_talkgroups; i++) {
        const rr_talkgroup_t *tg = &list->talkgroups[i];

        if (!show_encrypted && tg->encryption == RR_ENC_FULL)
            continue;

        const char *mode_str;
        switch (tg->mode) {
            case RR_MODE_ANALOG:  mode_str = "A"; break;
            case RR_MODE_DIGITAL: mode_str = "D"; break;
            case RR_MODE_MIXED:   mode_str = "M"; break;
            case RR_MODE_TDMA:    mode_str = "T"; break;
            default:              mode_str = "?"; break;
        }

        const char *enc_str;
        switch (tg->encryption) {
            case RR_ENC_NONE:    enc_str = " "; break;
            case RR_ENC_PARTIAL: enc_str = "P"; break;
            case RR_ENC_FULL:    enc_str = "E"; break;
            default:             enc_str = " "; break;
        }

        printf("%-8d %-4s %-3s %-20.20s %-40.40s %s\n",
               tg->tg_dec, mode_str, enc_str,
               tg->alpha_tag, tg->description, tg->tag);
        shown++;
    }

    printf("\nTotal: %d talkgroups", list->num_talkgroups);
    if (shown < list->num_talkgroups)
        printf(" (%d shown, %d encrypted hidden)", shown,
               list->num_talkgroups - shown);
    printf("\n");
}

void rr_print_sites(const rr_site_list_t *list)
{
    for (int i = 0; i < list->num_sites; i++) {
        const rr_site_t *site = &list->sites[i];
        printf("\nSite %d (RFSS %d): %s\n", site->site_number,
               site->rfss, site->description);
        printf("  Frequencies:\n");
        for (int j = 0; j < site->num_freqs; j++) {
            const rr_frequency_t *f = &site->freqs[j];
            printf("    %.4f MHz%s\n", f->frequency,
                   f->is_control ? " [CONTROL]" : "");
        }
    }
}

void rr_print_systems(const rr_system_list_t *list)
{
    printf("\n%-8s %-50s %s\n", "Sys ID", "Name", "Type");
    printf("-------- -------------------------------------------------- "
           "------------------------\n");
    for (int i = 0; i < list->num_systems; i++) {
        const rr_system_t *sys = &list->systems[i];
        printf("%-8d %-50.50s %s\n", sys->system_id, sys->name,
               sys->type_name);
    }
    printf("\nTotal: %d systems\n", list->num_systems);
}

/* ---- Cache ---- */

int rr_cache_save(const char *path, int system_id,
                  const rr_talkgroup_list_t *list)
{
    char filename[512];
    snprintf(filename, sizeof(filename), "%s/rr_tg_%d.csv", path, system_id);

    FILE *f = fopen(filename, "w");
    if (!f) {
        fprintf(stderr, "RadioReference: Cannot write cache file: %s\n", filename);
        return -1;
    }

    fprintf(f, "tg_dec,mode,enc,alpha_tag,description,tag\n");
    for (int i = 0; i < list->num_talkgroups; i++) {
        const rr_talkgroup_t *tg = &list->talkgroups[i];
        fprintf(f, "%d,%c,%d,\"%s\",\"%s\",\"%s\"\n",
                tg->tg_dec, (char)tg->mode, tg->encryption,
                tg->alpha_tag, tg->description, tg->tag);
    }

    fclose(f);
    printf("RadioReference: Cached %d talkgroups to %s\n",
           list->num_talkgroups, filename);
    return 0;
}

int rr_cache_load(const char *path, int system_id,
                  rr_talkgroup_list_t *out)
{
    memset(out, 0, sizeof(*out));

    char filename[512];
    snprintf(filename, sizeof(filename), "%s/rr_tg_%d.csv", path, system_id);

    FILE *f = fopen(filename, "r");
    if (!f) return -1;

    char line[1024];
    /* Skip header */
    if (!fgets(line, sizeof(line), f)) { fclose(f); return -1; }

    while (fgets(line, sizeof(line), f) && out->num_talkgroups < RR_MAX_TALKGROUPS) {
        rr_talkgroup_t *tg = &out->talkgroups[out->num_talkgroups];

        /* Parse: tg_dec,mode,enc,"alpha","desc","tag" */
        char *p = line;
        tg->tg_dec = (int)strtol(p, &p, 10);
        if (*p == ',') p++;
        tg->mode = (rr_tg_mode_t)*p; p++;
        if (*p == ',') p++;
        tg->encryption = (rr_tg_enc_t)strtol(p, &p, 10);
        if (*p == ',') p++;

        /* Parse quoted strings */
        char *fields[3] = { tg->alpha_tag, tg->description, tg->tag };
        size_t sizes[3] = { sizeof(tg->alpha_tag), sizeof(tg->description), sizeof(tg->tag) };
        for (int i = 0; i < 3; i++) {
            if (*p == '"') {
                p++;
                char *end = strchr(p, '"');
                if (end) {
                    size_t len = (size_t)(end - p);
                    if (len >= sizes[i]) len = sizes[i] - 1;
                    memcpy(fields[i], p, len);
                    fields[i][len] = '\0';
                    p = end + 1;
                }
            }
            if (*p == ',') p++;
        }

        if (tg->tg_dec > 0)
            out->num_talkgroups++;
    }

    fclose(f);
    printf("RadioReference: Loaded %d talkgroups from cache\n",
           out->num_talkgroups);
    return 0;
}

int rr_search_talkgroups(const rr_talkgroup_list_t *list, const char *query,
                         uint16_t *tg_ids_out, int max_results)
{
    int found = 0;

    /* Convert query to lowercase for case-insensitive search */
    char lquery[256];
    size_t qlen = strlen(query);
    if (qlen >= sizeof(lquery)) qlen = sizeof(lquery) - 1;
    for (size_t i = 0; i < qlen; i++)
        lquery[i] = (char)tolower((unsigned char)query[i]);
    lquery[qlen] = '\0';

    for (int i = 0; i < list->num_talkgroups && found < max_results; i++) {
        const rr_talkgroup_t *tg = &list->talkgroups[i];

        /* Check alpha tag */
        char lower[256];
        size_t len = strlen(tg->alpha_tag);
        if (len >= sizeof(lower)) len = sizeof(lower) - 1;
        for (size_t j = 0; j < len; j++)
            lower[j] = (char)tolower((unsigned char)tg->alpha_tag[j]);
        lower[len] = '\0';
        if (strstr(lower, lquery)) {
            tg_ids_out[found++] = (uint16_t)tg->tg_dec;
            continue;
        }

        /* Check description */
        len = strlen(tg->description);
        if (len >= sizeof(lower)) len = sizeof(lower) - 1;
        for (size_t j = 0; j < len; j++)
            lower[j] = (char)tolower((unsigned char)tg->description[j]);
        lower[len] = '\0';
        if (strstr(lower, lquery)) {
            tg_ids_out[found++] = (uint16_t)tg->tg_dec;
            continue;
        }

        /* Check tag */
        len = strlen(tg->tag);
        if (len >= sizeof(lower)) len = sizeof(lower) - 1;
        for (size_t j = 0; j < len; j++)
            lower[j] = (char)tolower((unsigned char)tg->tag[j]);
        lower[len] = '\0';
        if (strstr(lower, lquery)) {
            tg_ids_out[found++] = (uint16_t)tg->tg_dec;
            continue;
        }
    }

    return found;
}

#else /* !USE_CURL */

/* Stub implementations when libcurl is not available */

int rr_login(const rr_credentials_t *creds)
{
    (void)creds;
    fprintf(stderr, "RadioReference: Not available. Rebuild with CURL=1\n");
    return -1;
}

int rr_login_ex(const rr_credentials_t *creds, char *expires_out, size_t expires_sz)
{
    (void)creds; (void)expires_out; (void)expires_sz;
    fprintf(stderr, "RadioReference: Not available. Rebuild with CURL=1\n");
    return -1;
}

int rr_get_county_systems(const rr_credentials_t *creds, int county_id,
                          rr_system_list_t *out)
{
    (void)creds; (void)county_id; (void)out;
    fprintf(stderr, "RadioReference: Not available. Rebuild with CURL=1\n");
    return -1;
}

int rr_get_talkgroups(const rr_credentials_t *creds, int system_id,
                      rr_talkgroup_list_t *out)
{
    (void)creds; (void)system_id; (void)out;
    fprintf(stderr, "RadioReference: Not available. Rebuild with CURL=1\n");
    return -1;
}

int rr_get_sites(const rr_credentials_t *creds, int system_id,
                 rr_site_list_t *out)
{
    (void)creds; (void)system_id; (void)out;
    fprintf(stderr, "RadioReference: Not available. Rebuild with CURL=1\n");
    return -1;
}

int rr_get_zipinfo(const rr_credentials_t *creds, int zipcode,
                   rr_zipinfo_t *out)
{
    (void)creds; (void)zipcode; (void)out;
    fprintf(stderr, "RadioReference: Not available. Rebuild with CURL=1\n");
    return -1;
}

void rr_print_talkgroups(const rr_talkgroup_list_t *list, bool show_encrypted)
{ (void)list; (void)show_encrypted; }
void rr_print_sites(const rr_site_list_t *list)
{ (void)list; }
void rr_print_systems(const rr_system_list_t *list)
{ (void)list; }

int rr_cache_save(const char *path, int system_id,
                  const rr_talkgroup_list_t *list)
{ (void)path; (void)system_id; (void)list; return -1; }
int rr_cache_load(const char *path, int system_id,
                  rr_talkgroup_list_t *out)
{ (void)path; (void)system_id; (void)out; return -1; }
int rr_search_talkgroups(const rr_talkgroup_list_t *list, const char *query,
                         uint16_t *tg_ids_out, int max_results)
{ (void)list; (void)query; (void)tg_ids_out; (void)max_results; return 0; }

#endif /* USE_CURL */
