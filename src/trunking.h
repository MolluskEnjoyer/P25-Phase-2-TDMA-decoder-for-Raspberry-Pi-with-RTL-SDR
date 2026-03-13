/*
 * trunking.h - P25 Trunking Controller
 *
 * Manages the trunked radio workflow:
 * 1. Monitor Phase 1 control channel for channel grants
 * 2. Filter grants by target talkgroup
 * 3. Retune SDR to traffic channel when grant matches
 * 4. Decode Phase 2 TDMA traffic (voice)
 * 5. Return to control channel when call ends
 *
 * Supports:
 * - Multiple talkgroup filtering
 * - Channel grant tracking with timeout
 * - Automatic RTL-SDR frequency hopping
 * - Call activity monitoring
 */

#ifndef TRUNKING_H
#define TRUNKING_H

#include "p25p2_types.h"
#include "p25p1_tsbk.h"
#include <stdint.h>
#include <stdbool.h>
#include <inttypes.h>

/* Maximum tracked active calls */
#define MAX_ACTIVE_CALLS    32

/* Maximum talkgroups to monitor */
#define MAX_TALKGROUPS      64

/* Call timeout in seconds (return to control if no activity) */
#define CALL_TIMEOUT_SEC    3.0

/* Trunking state machine */
typedef enum {
    TRUNK_STATE_IDLE,           /* Not started */
    TRUNK_STATE_CONTROL,        /* Monitoring control channel */
    TRUNK_STATE_TUNING,         /* Retuning to traffic channel */
    TRUNK_STATE_TRAFFIC,        /* Decoding traffic channel */
    TRUNK_STATE_RETURNING,      /* Returning to control channel */
} trunk_state_t;

/* Active call entry */
typedef struct {
    uint16_t group_id;          /* Talkgroup */
    uint32_t source_id;         /* Source radio ID */
    double frequency;           /* Traffic channel frequency */
    uint16_t channel_num;       /* Raw channel number */
    double start_time;          /* When call started (epoch seconds) */
    double last_activity;       /* Last voice/signaling activity */
    bool active;
    bool encrypted;
} active_call_t;

/* Trunking controller context */
typedef struct {
    /* Configuration */
    double control_freq;        /* Control channel frequency in Hz */
    uint16_t target_talkgroups[MAX_TALKGROUPS];
    int num_talkgroups;
    bool follow_all;            /* If true, follow all talkgroups */

    /* State */
    trunk_state_t state;
    active_call_t calls[MAX_ACTIVE_CALLS];
    int active_call_index;      /* Currently-followed call index, or -1 */
    double current_freq;        /* Current tuned frequency */

    /* TSBK decoder for control channel */
    tsbk_decoder_t tsbk;

    /* Call statistics */
    int64_t total_grants;
    int64_t total_followed;
    int64_t total_timeouts;
    int64_t total_end_calls;

    /* Callbacks */
    void (*retune_callback)(double freq_hz, void *user_data);
    void (*call_start_callback)(uint16_t group_id, uint32_t source_id,
                                double freq, void *user_data);
    void (*call_end_callback)(uint16_t group_id, void *user_data);
    void *callback_data;

    int verbosity;
} trunk_controller_t;

/* Initialize trunking controller */
void trunk_init(trunk_controller_t *tc, double control_freq, int verbosity);

/* Add a talkgroup to monitor */
void trunk_add_talkgroup(trunk_controller_t *tc, uint16_t group_id);

/* Set to follow all talkgroups */
void trunk_follow_all(trunk_controller_t *tc, bool follow_all);

/* Start monitoring control channel */
void trunk_start(trunk_controller_t *tc);

/* Feed a dibit from the C4FM demod (control channel mode) */
void trunk_feed_control_dibit(trunk_controller_t *tc, dibit_t dibit);

/* Notify controller that voice activity was seen (traffic channel mode) */
void trunk_notify_voice(trunk_controller_t *tc);

/* Notify controller of PTT/END_PTT from Phase 2 decoder */
void trunk_notify_ptt(trunk_controller_t *tc, uint16_t group_id,
                      uint32_t source_id);
void trunk_notify_end_ptt(trunk_controller_t *tc, uint16_t group_id);

/* Check for call timeout (call periodically from main loop) */
void trunk_check_timeout(trunk_controller_t *tc, double current_time);

/* Get current state */
trunk_state_t trunk_get_state(const trunk_controller_t *tc);
const char *trunk_state_name(trunk_state_t state);

/* Is the controller currently on a traffic channel? */
bool trunk_on_traffic(const trunk_controller_t *tc);

/* Get the active call info (NULL if no active call) */
const active_call_t *trunk_get_active_call(const trunk_controller_t *tc);

/* Set callbacks */
void trunk_set_retune_callback(trunk_controller_t *tc,
    void (*cb)(double, void *), void *user_data);
void trunk_set_call_callbacks(trunk_controller_t *tc,
    void (*start_cb)(uint16_t, uint32_t, double, void *),
    void (*end_cb)(uint16_t, void *),
    void *user_data);

/* Print channel grant table */
void trunk_print_calls(const trunk_controller_t *tc);

/* Reset */
void trunk_reset(trunk_controller_t *tc);

#endif /* TRUNKING_H */
