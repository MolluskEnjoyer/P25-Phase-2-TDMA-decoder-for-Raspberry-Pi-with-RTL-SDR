/*
 * trunking.c - P25 Trunking Controller implementation
 *
 * State machine for monitoring P25 control channel, tracking channel grants,
 * and following target talkgroups to traffic channels.
 */

#include "trunking.h"
#include <string.h>
#include <stdio.h>
#include <math.h>
#include <time.h>

/* Get monotonic time in seconds */
static double get_monotonic_time(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return ts.tv_sec + ts.tv_nsec / 1e9;
}

/* ---- Internal: check if a talkgroup is in our watch list ---- */

static bool is_target_talkgroup(const trunk_controller_t *tc, uint16_t group_id)
{
    if (tc->follow_all) return true;

    for (int i = 0; i < tc->num_talkgroups; i++) {
        if (tc->target_talkgroups[i] == group_id)
            return true;
    }
    return false;
}

/* ---- Internal: find or create active call slot ---- */

static int find_call_slot(trunk_controller_t *tc, uint16_t group_id)
{
    /* Look for existing */
    for (int i = 0; i < MAX_ACTIVE_CALLS; i++) {
        if (tc->calls[i].active && tc->calls[i].group_id == group_id)
            return i;
    }
    /* Find empty slot */
    for (int i = 0; i < MAX_ACTIVE_CALLS; i++) {
        if (!tc->calls[i].active)
            return i;
    }
    return -1;  /* Full */
}

/* RTL-SDR R820T tuning range (Hz) — reject grants outside this */
#define RTLSDR_MIN_FREQ  24000000.0
#define RTLSDR_MAX_FREQ  1766000000.0

static bool freq_in_range(double freq)
{
    return freq >= RTLSDR_MIN_FREQ && freq <= RTLSDR_MAX_FREQ;
}

/* ---- TSBK grant callback ---- */

static void on_grant(const tsbk_grant_t *grant, void *user_data)
{
    trunk_controller_t *tc = (trunk_controller_t *)user_data;
    tc->total_grants++;

    if (!grant->valid) return;

    /* Process first channel grant */
    if (grant->group_id != 0 && grant->freq.frequency > 0.0) {
        if (!freq_in_range(grant->freq.frequency)) {
            if (tc->verbosity >= 1)
                printf("*** GRANT TG %u rejected: %.4f MHz outside tuner range ***\n",
                       grant->group_id, grant->freq.frequency / 1e6);
            return;
        }
        int slot = find_call_slot(tc, grant->group_id);
        if (slot >= 0) {
            active_call_t *call = &tc->calls[slot];
            call->group_id = grant->group_id;
            call->source_id = grant->source_id;
            call->frequency = grant->freq.frequency;
            call->channel_num = grant->channel_num;
            call->active = true;
            call->encrypted = grant->encrypted;

            if (call->start_time == 0.0) {
                call->start_time = get_monotonic_time();
                call->last_activity = call->start_time;
            }

            /* Check if this is our target talkgroup and we're on control */
            if (tc->state == TRUNK_STATE_CONTROL &&
                is_target_talkgroup(tc, grant->group_id)) {

                tc->active_call_index = slot;
                tc->state = TRUNK_STATE_TUNING;
                tc->total_followed++;

                if (tc->verbosity >= 1) {
                    printf("*** FOLLOWING TG %u → %.4f MHz (SRC=%u) ***\n",
                           grant->group_id, grant->freq.frequency / 1e6,
                           grant->source_id);
                }

                if (tc->call_start_callback) {
                    tc->call_start_callback(grant->group_id, grant->source_id,
                                            grant->freq.frequency,
                                            tc->callback_data);
                }

                /* Request retune */
                if (tc->retune_callback) {
                    tc->retune_callback(grant->freq.frequency, tc->callback_data);
                    tc->state = TRUNK_STATE_TRAFFIC;
                    tc->current_freq = grant->freq.frequency;
                }
            }
        }
    }

    /* Process second channel grant (for update messages) */
    if (grant->group_id_upd != 0 && grant->freq_upd.frequency > 0.0) {
        int slot = find_call_slot(tc, grant->group_id_upd);
        if (slot >= 0) {
            active_call_t *call = &tc->calls[slot];
            call->group_id = grant->group_id_upd;
            call->frequency = grant->freq_upd.frequency;
            call->channel_num = grant->channel_num_upd;
            call->active = true;
        }
    }
}

/* ---- TSBK status callback ---- */

static void on_status(const tsbk_net_status_t *status, void *user_data)
{
    trunk_controller_t *tc = (trunk_controller_t *)user_data;
    (void)status;

    if (tc->verbosity >= 2)
        printf("TRUNK: Network status updated\n");
}

/* ---- Public API ---- */

void trunk_init(trunk_controller_t *tc, double control_freq, int verbosity)
{
    memset(tc, 0, sizeof(trunk_controller_t));
    tc->control_freq = control_freq;
    tc->current_freq = control_freq;
    tc->verbosity = verbosity;
    tc->state = TRUNK_STATE_IDLE;
    tc->active_call_index = -1;

    tsbk_init(&tc->tsbk, verbosity);
    tsbk_set_grant_callback(&tc->tsbk, on_grant, tc);
    tsbk_set_status_callback(&tc->tsbk, on_status, tc);
}

void trunk_add_talkgroup(trunk_controller_t *tc, uint16_t group_id)
{
    if (tc->num_talkgroups < MAX_TALKGROUPS) {
        tc->target_talkgroups[tc->num_talkgroups++] = group_id;

        if (tc->verbosity >= 1)
            printf("TRUNK: Added talkgroup %u (total: %d)\n",
                   group_id, tc->num_talkgroups);
    }
}

void trunk_follow_all(trunk_controller_t *tc, bool follow_all)
{
    tc->follow_all = follow_all;
}

void trunk_start(trunk_controller_t *tc)
{
    tc->state = TRUNK_STATE_CONTROL;

    if (tc->verbosity >= 1) {
        printf("TRUNK: Monitoring control channel at %.4f MHz\n",
               tc->control_freq / 1e6);
        if (tc->follow_all) {
            printf("TRUNK: Following ALL talkgroups\n");
        } else {
            printf("TRUNK: Monitoring %d talkgroup(s):", tc->num_talkgroups);
            for (int i = 0; i < tc->num_talkgroups; i++)
                printf(" %u", tc->target_talkgroups[i]);
            printf("\n");
        }
    }

    /* Retune to control channel */
    if (tc->retune_callback) {
        tc->retune_callback(tc->control_freq, tc->callback_data);
        tc->current_freq = tc->control_freq;
    }
}

void trunk_feed_control_dibit(trunk_controller_t *tc, dibit_t dibit)
{
    if (tc->state != TRUNK_STATE_CONTROL) return;
    tsbk_feed_dibit(&tc->tsbk, dibit);
}

void trunk_notify_voice(trunk_controller_t *tc)
{
    if (tc->active_call_index >= 0 && tc->active_call_index < MAX_ACTIVE_CALLS) {
        tc->calls[tc->active_call_index].last_activity = get_monotonic_time();
    }
}

void trunk_notify_ptt(trunk_controller_t *tc, uint16_t group_id, uint32_t source_id)
{
    (void)source_id;
    if (tc->active_call_index >= 0 && tc->active_call_index < MAX_ACTIVE_CALLS) {
        tc->calls[tc->active_call_index].group_id = group_id;
    }
}

void trunk_notify_end_ptt(trunk_controller_t *tc, uint16_t group_id)
{
    if (tc->state != TRUNK_STATE_TRAFFIC) return;

    /* Check if this matches our active call */
    if (tc->active_call_index >= 0 && tc->active_call_index < MAX_ACTIVE_CALLS) {
        active_call_t *call = &tc->calls[tc->active_call_index];
        if (call->group_id == group_id || group_id == 0) {
            call->active = false;
            tc->total_end_calls++;

            if (tc->verbosity >= 1)
                printf("*** CALL END TG %u → returning to control ***\n", group_id);

            if (tc->call_end_callback)
                tc->call_end_callback(group_id, tc->callback_data);

            /* Return to control channel */
            tc->state = TRUNK_STATE_RETURNING;
            tc->active_call_index = -1;

            if (tc->retune_callback) {
                tc->retune_callback(tc->control_freq, tc->callback_data);
                tc->current_freq = tc->control_freq;
            }

            tc->state = TRUNK_STATE_CONTROL;
            tsbk_reset(&tc->tsbk);
        }
    }
}

void trunk_check_timeout(trunk_controller_t *tc, double current_time)
{
    if (tc->state != TRUNK_STATE_TRAFFIC) return;
    if (tc->active_call_index < 0) return;

    active_call_t *call = &tc->calls[tc->active_call_index];

    /* Check timeout — if no voice activity for CALL_TIMEOUT_SEC, return to control */
    if (call->last_activity > 0.0 &&
        (current_time - call->last_activity) > CALL_TIMEOUT_SEC) {

        tc->total_timeouts++;

        if (tc->verbosity >= 1)
            printf("*** CALL TIMEOUT TG %u (%.1fs) → returning to control ***\n",
                   call->group_id, current_time - call->last_activity);

        call->active = false;

        if (tc->call_end_callback)
            tc->call_end_callback(call->group_id, tc->callback_data);

        tc->active_call_index = -1;
        tc->state = TRUNK_STATE_RETURNING;

        if (tc->retune_callback) {
            tc->retune_callback(tc->control_freq, tc->callback_data);
            tc->current_freq = tc->control_freq;
        }

        tc->state = TRUNK_STATE_CONTROL;
        tsbk_reset(&tc->tsbk);
    }

    /* Expire old calls in the table */
    for (int i = 0; i < MAX_ACTIVE_CALLS; i++) {
        if (tc->calls[i].active && i != tc->active_call_index) {
            if (tc->calls[i].last_activity > 0.0 &&
                (current_time - tc->calls[i].last_activity) > 30.0) {
                tc->calls[i].active = false;
            }
        }
    }
}

trunk_state_t trunk_get_state(const trunk_controller_t *tc)
{
    return tc->state;
}

const char *trunk_state_name(trunk_state_t state)
{
    switch (state) {
        case TRUNK_STATE_IDLE:      return "IDLE";
        case TRUNK_STATE_CONTROL:   return "CONTROL";
        case TRUNK_STATE_TUNING:    return "TUNING";
        case TRUNK_STATE_TRAFFIC:   return "TRAFFIC";
        case TRUNK_STATE_RETURNING: return "RETURNING";
        default:                    return "UNKNOWN";
    }
}

bool trunk_on_traffic(const trunk_controller_t *tc)
{
    return tc->state == TRUNK_STATE_TRAFFIC;
}

const active_call_t *trunk_get_active_call(const trunk_controller_t *tc)
{
    if (tc->active_call_index >= 0 && tc->active_call_index < MAX_ACTIVE_CALLS)
        return &tc->calls[tc->active_call_index];
    return NULL;
}

void trunk_set_retune_callback(trunk_controller_t *tc,
    void (*cb)(double, void *), void *user_data)
{
    tc->retune_callback = cb;
    tc->callback_data = user_data;
}

void trunk_set_call_callbacks(trunk_controller_t *tc,
    void (*start_cb)(uint16_t, uint32_t, double, void *),
    void (*end_cb)(uint16_t, void *),
    void *user_data)
{
    tc->call_start_callback = start_cb;
    tc->call_end_callback = end_cb;
    tc->callback_data = user_data;
}

void trunk_print_calls(const trunk_controller_t *tc)
{
    printf("\n=== Active Calls ===\n");
    int count = 0;
    for (int i = 0; i < MAX_ACTIVE_CALLS; i++) {
        if (tc->calls[i].active) {
            const active_call_t *c = &tc->calls[i];
            printf("  TG=%-6u SRC=%-8u FREQ=%.4f MHz CH=%04X%s\n",
                   c->group_id, c->source_id, c->frequency / 1e6,
                   c->channel_num,
                   (i == tc->active_call_index) ? " [FOLLOWING]" : "");
            count++;
        }
    }
    if (count == 0) printf("  (none)\n");
    printf("====================\n");
}

void trunk_reset(trunk_controller_t *tc)
{
    tc->state = TRUNK_STATE_IDLE;
    tc->active_call_index = -1;
    memset(tc->calls, 0, sizeof(tc->calls));
    tsbk_reset(&tc->tsbk);
}
