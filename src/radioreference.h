/*
 * radioreference.h - RadioReference.com API Client
 *
 * Queries the RadioReference SOAP API to look up P25 systems,
 * talkgroups, sites, and frequencies by location or system ID.
 *
 * Requires a RadioReference.com premium account.
 * Build with CURL=1 to enable (requires libcurl).
 */

#ifndef RADIOREFERENCE_H
#define RADIOREFERENCE_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

/* Maximum entries */
#define RR_MAX_TALKGROUPS   2048
#define RR_MAX_SITES        64
#define RR_MAX_FREQUENCIES  128
#define RR_MAX_SYSTEMS      64

/* API endpoint */
#define RR_API_URL          "https://api.radioreference.com/soap2/"
#define RR_APP_KEY          "88969092"
#define RR_API_VERSION      "18"

/* Talkgroup mode */
typedef enum {
    RR_MODE_ANALOG   = 'A',
    RR_MODE_DIGITAL  = 'D',
    RR_MODE_MIXED    = 'M',
    RR_MODE_TDMA     = 'T',
    RR_MODE_UNKNOWN  = '?'
} rr_tg_mode_t;

/* Talkgroup encryption */
typedef enum {
    RR_ENC_NONE     = 0,
    RR_ENC_PARTIAL  = 1,
    RR_ENC_FULL     = 2
} rr_tg_enc_t;

/* Talkgroup entry */
typedef struct {
    int tg_id;                      /* RR database ID */
    int tg_dec;                     /* Decimal talkgroup value (used on-air) */
    char alpha_tag[64];             /* Short label */
    char description[256];          /* Full description */
    rr_tg_mode_t mode;
    rr_tg_enc_t encryption;
    char tag[64];                   /* Category tag (e.g., "Law Dispatch") */
    int category_id;
} rr_talkgroup_t;

/* Site frequency */
typedef struct {
    double frequency;               /* MHz */
    bool is_control;                /* Is this a control channel? */
    char type;                      /* 'd'=primary ctrl, 'a'=alt ctrl, other */
} rr_frequency_t;

/* Site entry */
typedef struct {
    int site_id;
    int site_number;
    char description[256];
    int rfss;
    rr_frequency_t freqs[RR_MAX_FREQUENCIES];
    int num_freqs;
} rr_site_t;

/* System entry */
typedef struct {
    int system_id;
    char name[256];
    char type_name[64];             /* E.g., "Project 25 Phase II" */
    int nac;
    int wacn;
    int system_num;                 /* P25 System ID */
} rr_system_t;

/* Zip code lookup result */
typedef struct {
    int county_id;
    int state_id;
    char county_name[128];
    char state_name[64];
    float lat, lon;
} rr_zipinfo_t;

/* API credentials */
typedef struct {
    char username[128];
    char password[128];
} rr_credentials_t;

/* API result / talkgroup list */
typedef struct {
    rr_talkgroup_t talkgroups[RR_MAX_TALKGROUPS];
    int num_talkgroups;
} rr_talkgroup_list_t;

/* API result / site list */
typedef struct {
    rr_site_t sites[RR_MAX_SITES];
    int num_sites;
} rr_site_list_t;

/* API result / system list */
typedef struct {
    rr_system_t systems[RR_MAX_SYSTEMS];
    int num_systems;
} rr_system_list_t;

/* ---- API Functions ---- */

/* Validate credentials (returns 0 on success, -1 on failure) */
int rr_login(const rr_credentials_t *creds);

/* Login with extended info - expires_out receives expiration date string */
int rr_login_ex(const rr_credentials_t *creds, char *expires_out, size_t expires_sz);

/* Look up systems in a county */
int rr_get_county_systems(const rr_credentials_t *creds, int county_id,
                          rr_system_list_t *out);

/* Look up talkgroups for a system (by RR system ID) */
int rr_get_talkgroups(const rr_credentials_t *creds, int system_id,
                      rr_talkgroup_list_t *out);

/* Look up sites and frequencies for a system */
int rr_get_sites(const rr_credentials_t *creds, int system_id,
                 rr_site_list_t *out);

/* Look up county/state by zip code */
int rr_get_zipinfo(const rr_credentials_t *creds, int zipcode,
                   rr_zipinfo_t *out);

/* ---- Display Helpers ---- */

/* Print talkgroup list to stdout in a formatted table */
void rr_print_talkgroups(const rr_talkgroup_list_t *list, bool show_encrypted);

/* Print site/frequency list */
void rr_print_sites(const rr_site_list_t *list);

/* Print system list */
void rr_print_systems(const rr_system_list_t *list);

/* ---- Cache ---- */

/* Save talkgroup list to a local CSV cache file */
int rr_cache_save(const char *path, int system_id,
                  const rr_talkgroup_list_t *list);

/* Load talkgroup list from cache (returns 0 on success) */
int rr_cache_load(const char *path, int system_id,
                  rr_talkgroup_list_t *out);

/* Get the talkgroup decimal IDs matching a search string */
int rr_search_talkgroups(const rr_talkgroup_list_t *list, const char *query,
                         uint16_t *tg_ids_out, int max_results);

#endif /* RADIOREFERENCE_H */
