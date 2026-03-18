/*
 * main.c - P25 Phase 2 TDMA Decoder
 *
 * Lightweight command-line decoder for APCO-25 Phase 2 (TIA-102.BBAC)
 * HDQPSK trunked radio communications.
 *
 * Modes:
 *   DECODE:  Direct traffic channel decode from file or RTL-SDR
 *   TRUNK:   Monitor P25 control channel, follow talkgroup grants,
 *            retune to traffic channels, decode voice, output live audio
 *
 * Pipeline: IQ Source → Baseband Filter → AGC → Costas PLL → Gardner Demod
 *           → Dibit Stream → Sync Detect → Superframe Assembly → Descramble
 *           → Timeslot Parse → MAC Message Decode → Voice Decode → Audio Output
 *
 * Build:  make                       (file sources only)
 *         make RTLSDR=1              (with RTL-SDR support)
 *         make RTLSDR=1 ALSA=1       (with RTL-SDR + live audio output)
 *
 * Usage:  p25p2_decoder -c config.conf
 *         p25p2_decoder -f recording.raw -t u8 -r 25000
 *         p25p2_decoder --trunk --control-freq 851000000 --tg 1234 --audio
 */

#define _POSIX_C_SOURCE 199309L

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <signal.h>
#include <stdarg.h>
#include <inttypes.h>
#include <time.h>
#include <math.h>

#include "p25p2_types.h"
#include "config.h"
#include "dsp.h"
#include "c4fm_demod.h"
#include "p25p2_framer.h"
#include "p25p2_decode.h"
#include "source.h"
#include "output.h"
#include "trunking.h"
#include "imbe_vocoder.h"
#include "audio_out.h"
#include "radioreference.h"
#include "webserver.h"
#include "fft.h"

#define VERSION "2.0.0"
#define BLOCK_SIZE 2048

/* Global run flag for signal handling */
volatile int g_running = 1;

/* Application context */
typedef struct {
    p25p2_config_t config;
    iq_source_t source;
    dqpsk_demod_t demod;            /* HDQPSK demod for Phase 2 traffic */
    p25p2_framer_t framer;
    p25p2_decoder_t decoder;
    output_ctx_t output;

    /* Trunking mode */
    trunk_controller_t trunk;
    c4fm_demod_t c4fm;              /* C4FM demod for Phase 1 control channel */

    /* Voice pipeline */
    imbe_vocoder_t vocoder[2];      /* One per TDMA timeslot */
    audio_out_t audio;
    bool audio_active;

    /* Statistics */
    int64_t total_samples;
    int64_t total_dibits;
    int64_t total_fragments;
    int64_t total_sync_losses;
    int64_t total_voice_frames;
} app_ctx_t;

static app_ctx_t g_app;

/* Web server state */
static int g_web_mode = 0;
static int g_web_port = 8080;
static char g_www_dir[512] = "./www";

/* ---- Signal Handler ---- */

static void signal_handler(int sig)
{
    (void)sig;
    g_running = 0;
    fprintf(stderr, "\nShutting down...\n");
}

/* ---- Callback Chain ---- */

/* Audio frame callback: vocoder → ALSA audio output */
static void on_audio_frame(const int16_t *samples, int count, void *user_data)
{
    app_ctx_t *app = (app_ctx_t *)user_data;
    if (app->audio_active) {
        audio_write_frame(&app->audio, samples, count);
    }
}

/* Voice callback: decoder → vocoder → audio */
static void on_voice(const uint8_t *ts_bits, int duid, int timeslot,
                     uint16_t group_id, uint32_t source_id, void *user_data)
{
    app_ctx_t *app = (app_ctx_t *)user_data;
    (void)group_id;
    (void)source_id;

    /* In trunking mode, notify controller of voice activity */
    if (app->config.mode == MODE_TRUNK) {
        trunk_notify_voice(&app->trunk);
    }

    /* Select vocoder for this timeslot (0 or 1) */
    int voc_idx = (timeslot >= 0 && timeslot <= 1) ? timeslot : 0;
    app->total_voice_frames++;

    /* Decode voice through vocoder → audio output */
    vocoder_process_timeslot(&app->vocoder[voc_idx], ts_bits, duid,
                             on_audio_frame, app);
}

/* Dibit callback: demod → framer (Phase 2 traffic channel) */
static void on_dibit(dibit_t dibit, void *user_data)
{
    app_ctx_t *app = (app_ctx_t *)user_data;
    app->total_dibits++;
    framer_feed_dibit(&app->framer, dibit);
}

/* Dibit callback for C4FM control channel: c4fm → trunking controller */
static void on_control_dibit(dibit_t dibit, void *user_data)
{
    app_ctx_t *app = (app_ctx_t *)user_data;
    app->total_dibits++;
    /* Pass analog symbol value for soft sync detection */
    app->trunk.tsbk.pending_soft = app->c4fm.last_sym_value;
    trunk_feed_control_dibit(&app->trunk, dibit);
}

/* Fragment callback: framer → decoder */
static void on_fragment(superframe_fragment_t *fragment, void *user_data)
{
    app_ctx_t *app = (app_ctx_t *)user_data;
    app->total_fragments++;
    decoder_process_fragment(&app->decoder, fragment);
}

/* Message callback: decoder → output */
static void on_message(const char *msg, int timeslot, void *user_data)
{
    app_ctx_t *app = (app_ctx_t *)user_data;
    output_message(&app->output, msg, timeslot);
}

/* Sync notification callback */
static void on_sync(bool locked, void *user_data)
{
    app_ctx_t *app = (app_ctx_t *)user_data;
    if (locked) {
        output_message(&app->output, "*** SYNC ACQUIRED ***", -1);
    } else {
        app->total_sync_losses++;
        output_message(&app->output, "*** SYNC LOST ***", -1);
    }
}

/* Retune callback: trunking controller → RTL-SDR
 * Also resets the appropriate demodulator/framer for the new channel. */
static void on_retune(double freq_hz, void *user_data)
{
    app_ctx_t *app = (app_ctx_t *)user_data;
    if (app->config.verbosity >= 1) {
        fprintf(stderr, "[TRUNK] Retuning to %.6f MHz\n", freq_hz / 1e6);
    }
    source_retune(&app->source, freq_hz);

    /* Determine which demod chain to reset based on direction of retune.
     * If we're going to the control freq → reset C4FM for fresh sync.
     * If we're going to a traffic freq → reset DQPSK demod + framer. */
    double ctrl = app->config.control_freq;
    if (fabs(freq_hz - ctrl) < 1000.0) {
        /* Returning to control channel */
        c4fm_reset(&app->c4fm);
    } else {
        /* Going to traffic channel */
        demod_reset(&app->demod);
        framer_reset(&app->framer);
    }
}

/* Call start callback: trunking controller → UI + pipeline reset */
static void on_call_start(uint16_t group_id, uint32_t source_id,
                          double freq, void *user_data)
{
    app_ctx_t *app = (app_ctx_t *)user_data;
    char msg[256];
    snprintf(msg, sizeof(msg),
             "*** CALL START: TG=%u SRC=%u FREQ=%.6f MHz ***",
             group_id, source_id, freq / 1e6);
    output_message(&app->output, msg, -1);

    /* Reset Phase 2 demod + framer so they start with clean state
     * on the new traffic frequency. Stale PLL/timing state from the
     * control channel (or a previous traffic channel) will prevent
     * sync acquisition. */
    demod_reset(&app->demod);
    framer_reset(&app->framer);
}

/* Call end callback: trunking controller → UI + pipeline reset */
static void on_call_end(uint16_t group_id, void *user_data)
{
    app_ctx_t *app = (app_ctx_t *)user_data;
    char msg[128];
    snprintf(msg, sizeof(msg), "*** CALL END: TG=%u ***", group_id);
    output_message(&app->output, msg, -1);

    /* Reset C4FM demod so control channel sync re-acquires cleanly
     * after we retune back from the traffic channel. */
    c4fm_reset(&app->c4fm);
}

/* PTT/END_PTT callback: Phase 2 decoder → trunking controller.
 * This closes the feedback loop: the decoder tells the trunking controller
 * when a call actually starts/ends on the traffic channel. */
static void on_ptt(bool is_ptt, uint16_t group_id, uint32_t source_id,
                   void *user_data)
{
    app_ctx_t *app = (app_ctx_t *)user_data;
    if (app->config.mode != MODE_TRUNK) return;

    if (is_ptt) {
        trunk_notify_ptt(&app->trunk, group_id, source_id);
    } else {
        trunk_notify_end_ptt(&app->trunk, group_id);
    }
}

/* ---- Usage ---- */

static void print_usage(const char *prog)
{
    printf("P25 Phase 2 TDMA Decoder v%s\n", VERSION);
    printf("Lightweight C decoder for APCO-25 Phase 2 HDQPSK\n\n");
    printf("Usage:\n");
    printf("  %s -c <config.conf>                    Load from config file\n", prog);
    printf("  %s -f <file> -t <type> [-r <rate>]     Decode from IQ file\n", prog);
    printf("  %s --trunk --control-freq <Hz> -g <TG> Trunking mode\n", prog);
    printf("  %s --help                              Show this help\n\n", prog);
    printf("Options:\n");
    printf("  -c, --config <file>    Configuration file path\n");
    printf("  -f, --file <file>      Input IQ file path\n");
    printf("  -t, --type <type>      File type: u8, s16, f32\n");
    printf("  -r, --rate <Hz>        Sample rate (default: 25000)\n");
    printf("  -w, --wacn <hex>       WACN for scrambling (hex)\n");
    printf("  -s, --system <hex>     System ID for scrambling (hex)\n");
    printf("  -n, --nac <hex>        NAC for scrambling (hex)\n");
    printf("  -v, --verbose          Increase verbosity (can repeat)\n");
    printf("  -q, --quiet            Minimal output\n");
    printf("  -o, --output <file>    Log output to file\n");
    printf("  --no-auto-scramble     Disable scramble auto-detection\n");
    printf("  --help                 Show this help message\n\n");
    printf("Trunking options:\n");
    printf("  --trunk                Enable trunking mode\n");
    printf("  --control-freq <Hz>    Control channel frequency (Hz)\n");
    printf("  -g, --tg <ID>         Talkgroup to follow (repeatable)\n");
    printf("  --follow-all           Follow all talkgroups\n");
    printf("  --audio                Enable live audio output\n");
    printf("  --audio-device <name>  ALSA device (default: \"default\")\n");
    printf("  --volume <0-100>       Audio volume (default: 80)\n\n");
    printf("RTL-SDR options:\n");
    printf("  --rtlsdr               Use RTL-SDR as source\n");
    printf("  --rtl-device <index>   RTL-SDR device index (default: 0)\n");
    printf("  --rtl-gain <dB>        RTL-SDR gain in dB (0=auto, default: 0)\n");
    printf("  --rtl-ppm <ppm>        RTL-SDR frequency correction PPM\n\n");
    printf("RadioReference lookup options:\n");
    printf("  --rr-user <user>       RadioReference.com username\n");
    printf("  --rr-pass <pass>       RadioReference.com password\n");
    printf("  --rr-zipcode <zip>     Find P25 systems near zip code\n");
    printf("  --rr-system <id>       Look up talkgroups for RR system ID\n");
    printf("  --rr-search <text>     Search talkgroups (use with --rr-system)\n\n");
    printf("Web interface options:\n");
    printf("  --web                  Start web control interface\n");
    printf("  --web-port <port>      Web server port (default: 8080)\n");
    printf("  --www-dir <path>       Path to www/ directory (default: ./www)\n\n");
    printf("File types:\n");
    printf("  u8   - Unsigned 8-bit IQ (rtl_sdr raw format)\n");
    printf("  s16  - Signed 16-bit IQ (WAV baseband)\n");
    printf("  f32  - 32-bit float IQ\n\n");
    printf("Examples:\n");
    printf("  %s -c p25p2.conf\n", prog);
    printf("  %s -f capture.raw -t u8 -r 25000 -v\n", prog);
    printf("  %s --rtlsdr --trunk --control-freq 851000000 -g 1234 --audio\n", prog);
    printf("  %s --rtlsdr --trunk --control-freq 851000000 --follow-all --audio -v\n", prog);
    printf("  %s --rr-user myuser --rr-pass mypass --rr-zipcode 76102\n", prog);
    printf("  %s --rr-user myuser --rr-pass mypass --rr-system 8043\n", prog);
    printf("  %s --web --web-port 8080\n", prog);
}

/* ---- Command Line Parsing ---- */

static int parse_args(int argc, char **argv, p25p2_config_t *cfg)
{
    config_init(cfg);

    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "--help") == 0 || strcmp(argv[i], "-h") == 0) {
            print_usage(argv[0]);
            exit(0);
        }
        else if ((strcmp(argv[i], "-c") == 0 || strcmp(argv[i], "--config") == 0) && i + 1 < argc) {
            if (config_load(cfg, argv[++i]) != 0)
                return -1;
        }
        else if ((strcmp(argv[i], "-f") == 0 || strcmp(argv[i], "--file") == 0) && i + 1 < argc) {
            strncpy(cfg->source_file, argv[++i], sizeof(cfg->source_file) - 1);
        }
        else if ((strcmp(argv[i], "-t") == 0 || strcmp(argv[i], "--type") == 0) && i + 1 < argc) {
            i++;
            if (strcmp(argv[i], "u8") == 0) cfg->source_type = SOURCE_FILE_U8;
            else if (strcmp(argv[i], "s16") == 0) cfg->source_type = SOURCE_FILE_S16;
            else if (strcmp(argv[i], "f32") == 0) cfg->source_type = SOURCE_FILE_F32;
            else { fprintf(stderr, "Unknown file type: %s\n", argv[i]); return -1; }
        }
        else if ((strcmp(argv[i], "-r") == 0 || strcmp(argv[i], "--rate") == 0) && i + 1 < argc) {
            cfg->sample_rate = atof(argv[++i]);
        }
        else if ((strcmp(argv[i], "-w") == 0 || strcmp(argv[i], "--wacn") == 0) && i + 1 < argc) {
            cfg->scramble.wacn = (int)strtol(argv[++i], NULL, 0);
            cfg->auto_detect_scramble = false;
        }
        else if ((strcmp(argv[i], "-s") == 0 || strcmp(argv[i], "--system") == 0) && i + 1 < argc) {
            cfg->scramble.system = (int)strtol(argv[++i], NULL, 0);
            cfg->auto_detect_scramble = false;
        }
        else if ((strcmp(argv[i], "-n") == 0 || strcmp(argv[i], "--nac") == 0) && i + 1 < argc) {
            cfg->scramble.nac = (int)strtol(argv[++i], NULL, 0);
            cfg->auto_detect_scramble = false;
        }
        else if (strcmp(argv[i], "-v") == 0 || strcmp(argv[i], "--verbose") == 0) {
            cfg->verbosity++;
        }
        else if (strcmp(argv[i], "-q") == 0 || strcmp(argv[i], "--quiet") == 0) {
            cfg->verbosity = 0;
        }
        else if ((strcmp(argv[i], "-o") == 0 || strcmp(argv[i], "--output") == 0) && i + 1 < argc) {
            strncpy(cfg->output_file, argv[++i], sizeof(cfg->output_file) - 1);
            cfg->output_mode = OUTPUT_BOTH;
        }
        else if (strcmp(argv[i], "--no-auto-scramble") == 0) {
            cfg->auto_detect_scramble = false;
        }
        else if (strcmp(argv[i], "--trunk") == 0) {
            cfg->mode = MODE_TRUNK;
        }
        else if (strcmp(argv[i], "--control-freq") == 0 && i + 1 < argc) {
            cfg->control_freq = strtod(argv[++i], NULL);
            if (cfg->mode != MODE_TRUNK) cfg->mode = MODE_TRUNK;
        }
        else if ((strcmp(argv[i], "-g") == 0 || strcmp(argv[i], "--tg") == 0) && i + 1 < argc) {
            if (cfg->num_talkgroups < CONFIG_MAX_TALKGROUPS) {
                cfg->talkgroups[cfg->num_talkgroups++] = (uint16_t)atoi(argv[++i]);
            } else {
                fprintf(stderr, "Warning: max %d talkgroups supported\n", CONFIG_MAX_TALKGROUPS);
                i++;
            }
        }
        else if (strcmp(argv[i], "--follow-all") == 0) {
            cfg->follow_all_talkgroups = true;
        }
        else if (strcmp(argv[i], "--audio") == 0) {
            cfg->audio_enabled = true;
        }
        else if (strcmp(argv[i], "--audio-device") == 0 && i + 1 < argc) {
            strncpy(cfg->audio_device, argv[++i], sizeof(cfg->audio_device) - 1);
            cfg->audio_enabled = true;
        }
        else if (strcmp(argv[i], "--volume") == 0 && i + 1 < argc) {
            int vol = atoi(argv[++i]);
            if (vol < 0) vol = 0;
            if (vol > 100) vol = 100;
            cfg->audio_volume = vol / 100.0f;
        }
        else if (strcmp(argv[i], "--rr-user") == 0 && i + 1 < argc) {
            strncpy(cfg->rr_username, argv[++i], sizeof(cfg->rr_username) - 1);
        }
        else if (strcmp(argv[i], "--rr-pass") == 0 && i + 1 < argc) {
            strncpy(cfg->rr_password, argv[++i], sizeof(cfg->rr_password) - 1);
        }
        else if (strcmp(argv[i], "--rr-system") == 0 && i + 1 < argc) {
            cfg->rr_system_id = atoi(argv[++i]);
        }
        else if (strcmp(argv[i], "--rr-zipcode") == 0 && i + 1 < argc) {
            cfg->rr_zipcode = atoi(argv[++i]);
        }
        else if (strcmp(argv[i], "--rr-search") == 0 && i + 1 < argc) {
            /* Handled after parse_args in main - just skip the value */
            i++;
        }
        else if (strcmp(argv[i], "--web") == 0) {
            g_web_mode = 1;
        }
        else if (strcmp(argv[i], "--web-port") == 0 && i + 1 < argc) {
            g_web_port = atoi(argv[++i]);
            g_web_mode = 1;
        }
        else if (strcmp(argv[i], "--www-dir") == 0 && i + 1 < argc) {
            strncpy(g_www_dir, argv[++i], sizeof(g_www_dir) - 1);
        }
        else if (strcmp(argv[i], "--rtlsdr") == 0) {
            cfg->source_type = SOURCE_RTLSDR;
        }
        else if (strcmp(argv[i], "--rtl-device") == 0 && i + 1 < argc) {
            cfg->rtlsdr_device_index = atoi(argv[++i]);
        }
        else if (strcmp(argv[i], "--rtl-gain") == 0 && i + 1 < argc) {
            cfg->rtlsdr_gain = atoi(argv[++i]);
        }
        else if (strcmp(argv[i], "--rtl-ppm") == 0 && i + 1 < argc) {
            cfg->rtlsdr_ppm = atoi(argv[++i]);
        }
        else {
            fprintf(stderr, "Unknown argument: %s\n", argv[i]);
            return -1;
        }
    }

    return 0;
}

/* ---- Main Processing Loops ---- */

/* Standard decode mode (direct traffic channel decode) */
static int run_decoder(app_ctx_t *app)
{
    float i_buf[BLOCK_SIZE];
    float q_buf[BLOCK_SIZE];

    printf("P25 Phase 2 Decoder v%s - Decode Mode\n", VERSION);
    config_print(&app->config);
    printf("\nDecoding... (Ctrl+C to stop)\n\n");

    while (g_running && source_has_data(&app->source)) {
        int n = source_read(&app->source, i_buf, q_buf, BLOCK_SIZE);
        if (n <= 0) {
            printf("DIAG:SDR DECODE LOOP EXIT: source_read=%d eof=%d open=%d\n",
                   n, app->source.eof, app->source.is_open);
            fflush(stdout);
            break;
        }

        app->total_samples += n;
        demod_process(&app->demod, i_buf, q_buf, n);
    }

    return 0;
}

/* Trunking mode: monitor control channel, follow grants, decode voice */
static int run_trunking(app_ctx_t *app)
{
    float i_buf[BLOCK_SIZE];
    float q_buf[BLOCK_SIZE];

    printf("P25 Phase 2 Decoder v%s - Trunking Mode\n", VERSION);
    config_print(&app->config);

    printf("\nControl channel: %.6f MHz\n", app->config.control_freq / 1e6);
    if (app->config.follow_all_talkgroups) {
        printf("Following: ALL talkgroups\n");
    } else {
        printf("Following %d talkgroup(s):", app->config.num_talkgroups);
        for (int i = 0; i < app->config.num_talkgroups; i++)
            printf(" %u", app->config.talkgroups[i]);
        printf("\n");
    }
    if (app->audio_active) {
        printf("Audio output: enabled (%s)\n", app->audio.device_name);
    }
    printf("\nMonitoring... (Ctrl+C to stop)\n\n");

    /* Start on control channel */
    trunk_start(&app->trunk);

    /* Enable waterfall raw-sample capture (toggled by web UI) */
    app->source.wf_capture = true;

    struct timespec ts;
    double last_fft_time = 0.0;
    double last_wf_time  = 0.0;
    double last_chan_time = 0.0;
    double last_tuner_time = 0.0;
    double last_diag_time = 0.0;
    while (g_running && source_has_data(&app->source)) {
        int n = source_read(&app->source, i_buf, q_buf, BLOCK_SIZE);
        if (n <= 0) {
            printf("DIAG:SDR TRUNK LOOP EXIT: source_read=%d eof=%d open=%d\n",
                   n, app->source.eof, app->source.is_open);
            fflush(stdout);
            break;
        }

        app->total_samples += n;

        trunk_state_t state = trunk_get_state(&app->trunk);

        if (state == TRUNK_STATE_CONTROL ||
            state == TRUNK_STATE_IDLE ||
            state == TRUNK_STATE_RETURNING) {
            /* On control channel: use C4FM demod → trunking controller */
            c4fm_process(&app->c4fm, i_buf, q_buf, n);
        } else if (state == TRUNK_STATE_TRAFFIC) {
            /* On traffic channel: use DQPSK demod → framer → decoder */
            demod_process(&app->demod, i_buf, q_buf, n);
        }

        /* Check for call timeout periodically */
        clock_gettime(CLOCK_MONOTONIC, &ts);
        double now = ts.tv_sec + ts.tv_nsec / 1e9;
        trunk_check_timeout(&app->trunk, now);

        /* Emit FFT spectrum data every ~500ms for the web UI */
        if (now - last_fft_time >= 0.5 && n >= FFT_SIZE) {
            /* Narrow-band spectrum (legacy, post-decimation) */
            int bins[FFT_BINS];
            fft_spectrum(i_buf, q_buf, n, bins);
            printf("SPECTRUM:");
            for (int si = 0; si < FFT_BINS; si++)
                printf("%s%d", si ? "," : "", bins[si]);
            printf("\n");

            /* Wideband spectrum (pre-decimation, 512 bins) for full-bandwidth display */
            if (app->source.wf_capture && app->source.wf_len > 0) {
                int wb_bins[WF_FFT_BINS];
                fft_wideband_spectrum(app->source.wf_i, app->source.wf_q,
                                      app->source.wf_len, wb_bins);
                printf("WBSPECTRUM:");
                for (int si = 0; si < WF_FFT_BINS; si++)
                    printf("%s%d", si ? "," : "", wb_bins[si]);
                printf("\n");
            }

            fflush(stdout);
            last_fft_time = now;
        }

        /* Emit tuner metadata every ~5 seconds for frequency axis display */
        if (now - last_tuner_time >= 5.0) {
            double capture_rate = app->source.sample_rate;
            double center = app->source.frequency;
            printf("TUNER:%.0f,%.0f\n", center, capture_rate);
            fflush(stdout);
            last_tuner_time = now;
        }

        /* Emit wideband waterfall row every ~100ms (pre-decimation data) */
        if (app->source.wf_capture && app->source.wf_len > 0 &&
            now - last_wf_time >= 0.1) {
            uint8_t wf_row[WF_FFT_BINS];
            fft_waterfall(app->source.wf_i, app->source.wf_q,
                          app->source.wf_len, wf_row);
            printf("WATERFALL:");
            for (int wi = 0; wi < WF_FFT_BINS; wi++)
                printf("%s%d", wi ? "," : "", wf_row[wi]);
            printf("\n");
            fflush(stdout);
            last_wf_time = now;
        }

        /* Emit trunking diagnostic every ~10 seconds */
        if (now - last_diag_time >= 10.0) {
            printf("DIAG:TRUNK state=%d synced=%d inv=%d tsbks=%d crc_fail=%d grants=%d followed=%d bands=",
                   (int)state,
                   app->trunk.tsbk.synced ? 1 : 0,
                   app->trunk.tsbk.polarity_inverted ? 1 : 0,
                   app->trunk.tsbk.tsbk_count,
                   app->trunk.tsbk.crc_fail_count,
                   app->trunk.total_grants,
                   app->trunk.total_followed);
            for (int bi = 0; bi < MAX_FREQ_BANDS; bi++) {
                if (app->trunk.tsbk.freq_bands[bi].valid)
                    printf("%d:%.1fMHz ", bi, app->trunk.tsbk.freq_bands[bi].base_freq / 1e6);
            }
            printf("\n");
            fflush(stdout);
            last_diag_time = now;
        }

        /* Emit channel table every ~2 seconds for web UI */
        if (now - last_chan_time >= 2.0) {
            printf("CHANNELS:");
            /* Show CONTROL entry — status reflects whether we're currently
             * on the control channel or have followed a call to traffic */
            const char *ctrl_status = (state == TRUNK_STATE_TRAFFIC ||
                                       state == TRUNK_STATE_TUNING)
                                      ? "CONTROL" : "CONTROL";
            printf("%s,P25-1,---,---,---,---,%.4f,Control",
                   ctrl_status, app->config.control_freq / 1e6);

            /* Show each tracked call — the one being followed is ACTIVE,
             * other known calls show as CALL */
            for (int ci = 0; ci < MAX_ACTIVE_CALLS; ci++) {
                if (app->trunk.calls[ci].active) {
                    const char *cst;
                    if (ci == app->trunk.active_call_index &&
                        state == TRUNK_STATE_TRAFFIC)
                        cst = "ACTIVE";
                    else
                        cst = "CALL";
                    printf("|%s,P25-2,%u,%u,---,%u,%.4f,TRAFFIC",
                           cst,
                           app->trunk.calls[ci].source_id,
                           app->trunk.calls[ci].group_id,
                           app->trunk.calls[ci].channel_num,
                           app->trunk.calls[ci].frequency / 1e6);
                }
            }
            printf("\n");
            fflush(stdout);
            last_chan_time = now;
        }
    }

    return 0;
}

/* ---- Initialize subsystems for trunking mode ---- */

static int init_trunking(app_ctx_t *app)
{
    /* Initialize trunking controller */
    trunk_init(&app->trunk, app->config.control_freq, app->config.verbosity);

    /* Set expected NAC for Chase decoder NAC-guided filtering */
    if (app->config.scramble.nac != 0)
        tsbk_set_expected_nac(&app->trunk.tsbk, (uint16_t)app->config.scramble.nac);

    /* Add talkgroups to follow */
    if (app->config.follow_all_talkgroups) {
        trunk_follow_all(&app->trunk, true);
    } else {
        for (int i = 0; i < app->config.num_talkgroups; i++) {
            trunk_add_talkgroup(&app->trunk, app->config.talkgroups[i]);
        }
    }

    /* Set trunking callbacks */
    trunk_set_retune_callback(&app->trunk, on_retune, app);
    trunk_set_call_callbacks(&app->trunk, on_call_start, on_call_end, app);

    /* Initialize C4FM demodulator for Phase 1 control channel.
     * sample_rate in config is the effective (post-decimation) rate. */
    c4fm_init(&app->c4fm, app->config.sample_rate);
    c4fm_set_callback(&app->c4fm, on_control_dibit, app);
    c4fm_start(&app->c4fm);

    /* Initialize vocoders (one per TDMA timeslot) */
    vocoder_init(&app->vocoder[0]);
    vocoder_init(&app->vocoder[1]);

    /* Initialize audio output if enabled */
    app->audio_active = false;
    if (app->config.audio_enabled) {
        const char *dev = app->config.audio_device[0] ? app->config.audio_device : NULL;
        if (audio_init(&app->audio, dev) == 0) {
            audio_set_volume(&app->audio, app->config.audio_volume);
            app->audio_active = true;
        } else {
            fprintf(stderr, "Warning: Audio output failed to initialize, continuing without audio\n");
        }
    }

    /* Wire voice callback from decoder */
    decoder_set_voice_callback(&app->decoder, on_voice, app);

    /* Wire PTT/END_PTT callback so trunking controller knows when calls
     * start/end on the traffic channel (enables return to control). */
    decoder_set_ptt_callback(&app->decoder, on_ptt, app);

    return 0;
}

static void cleanup_trunking(app_ctx_t *app)
{
    c4fm_stop(&app->c4fm);
    if (app->audio_active) {
        audio_flush(&app->audio);
        audio_close(&app->audio);
        app->audio_active = false;
    }
}

/* ---- Main ---- */

int main(int argc, char **argv)
{
    memset(&g_app, 0, sizeof(app_ctx_t));

    /* Parse arguments */
    if (argc < 2) {
        print_usage(argv[0]);
        return 1;
    }

    if (parse_args(argc, argv, &g_app.config) != 0)
        return 1;

    /* ---- Web interface mode ---- */
    if (g_web_mode) {
        signal(SIGINT, signal_handler);
        signal(SIGTERM, signal_handler);

        web_server_t ws;
        web_init(&ws);
        if (web_start(&ws, g_web_port, g_www_dir) != 0)
            return 1;
        web_run(&ws);
        return 0;
    }

    /* ---- RadioReference lookup mode ---- */
    if (g_app.config.rr_zipcode > 0 || g_app.config.rr_system_id > 0) {
        rr_credentials_t creds;
        memset(&creds, 0, sizeof(creds));
        strncpy(creds.username, g_app.config.rr_username, sizeof(creds.username) - 1);
        strncpy(creds.password, g_app.config.rr_password, sizeof(creds.password) - 1);

        if (creds.username[0] == '\0' || creds.password[0] == '\0') {
            fprintf(stderr, "Error: RadioReference requires --rr-user and --rr-pass\n");
            return 1;
        }

        printf("RadioReference: Logging in...\n");
        if (rr_login(&creds) != 0)
            return 1;

        /* Zip code lookup → show systems in that county */
        if (g_app.config.rr_zipcode > 0 && g_app.config.rr_system_id == 0) {
            rr_zipinfo_t zip;
            if (rr_get_zipinfo(&creds, g_app.config.rr_zipcode, &zip) != 0)
                return 1;
            printf("\nZip %d: %s County, %s\n",
                   g_app.config.rr_zipcode, zip.county_name, zip.state_name);

            rr_system_list_t systems;
            if (rr_get_county_systems(&creds, zip.county_id, &systems) != 0)
                return 1;
            rr_print_systems(&systems);
            printf("\nUse --rr-system <ID> to see talkgroups for a system.\n");
            return 0;
        }

        /* System ID lookup → show talkgroups and sites */
        if (g_app.config.rr_system_id > 0) {
            rr_talkgroup_list_t tglist;
            if (rr_get_talkgroups(&creds, g_app.config.rr_system_id, &tglist) != 0)
                return 1;

            /* Check for --rr-search filter */
            const char *search = NULL;
            for (int i = 1; i < argc; i++) {
                if (strcmp(argv[i], "--rr-search") == 0 && i + 1 < argc) {
                    search = argv[i + 1];
                    break;
                }
            }

            if (search) {
                printf("\nSearch results for \"%s\":\n", search);
                uint16_t results[256];
                int found = rr_search_talkgroups(&tglist, search, results, 256);
                if (found > 0) {
                    printf("\n%-8s %-20s %s\n", "TG ID", "Alpha Tag", "Description");
                    printf("-------- -------------------- ----------------------------------------\n");
                    for (int i = 0; i < found; i++) {
                        for (int j = 0; j < tglist.num_talkgroups; j++) {
                            if (tglist.talkgroups[j].tg_dec == results[i]) {
                                printf("%-8d %-20.20s %s\n",
                                       tglist.talkgroups[j].tg_dec,
                                       tglist.talkgroups[j].alpha_tag,
                                       tglist.talkgroups[j].description);
                                break;
                            }
                        }
                    }
                    printf("\n%d matches. Use -g <TG ID> to follow a talkgroup.\n", found);
                } else {
                    printf("No talkgroups matching \"%s\"\n", search);
                }
            } else {
                rr_print_talkgroups(&tglist, false);
            }

            /* Also show sites */
            rr_site_list_t sites;
            if (rr_get_sites(&creds, g_app.config.rr_system_id, &sites) == 0) {
                rr_print_sites(&sites);
            }

            /* Cache the talkgroup list */
            rr_cache_save(".", g_app.config.rr_system_id, &tglist);

            return 0;
        }
    }

    /* Validate config */
    if (g_app.config.mode == MODE_TRUNK) {
        /* Trunking mode requires RTL-SDR and a control frequency */
        if (g_app.config.source_type != SOURCE_RTLSDR && g_app.config.source_file[0] == '\0') {
            fprintf(stderr, "Error: Trunking mode requires RTL-SDR or an IQ source\n");
            return 1;
        }
        if (g_app.config.control_freq <= 0) {
            fprintf(stderr, "Error: Trunking mode requires --control-freq <Hz>\n");
            return 1;
        }
        if (g_app.config.num_talkgroups == 0 && !g_app.config.follow_all_talkgroups) {
            fprintf(stderr, "Error: Specify talkgroups with -g <ID> or use --follow-all\n");
            return 1;
        }
        /* Set initial frequency to control channel */
        g_app.config.frequency = g_app.config.control_freq;
    } else {
        if (g_app.config.source_type != SOURCE_RTLSDR && g_app.config.source_file[0] == '\0') {
            fprintf(stderr, "Error: No input source specified. Use -f <file> or -c <config>\n");
            return 1;
        }
    }

    /* Auto-configure RTL-SDR sample rate and decimation.
     * We need an effective processing rate of ~48 kHz for P25.
     * Capture at 2.4 MHz for wideband spectrum/waterfall display,
     * decimate by 50 → 48 kHz effective processing rate.
     *
     * sample_rate in config is the EFFECTIVE (post-decimation) processing rate.
     * But users often put the RTL-SDR capture rate (e.g., 2400000) instead.
     * Detect this and auto-compute decimation. */
    if (g_app.config.source_type == SOURCE_RTLSDR) {
        if (g_app.config.sample_rate >= 225001) {
            /* sample_rate looks like an RTL-SDR capture rate, not a processing rate.
             * Auto-compute decimation to get ~48 kHz effective rate. */
            double capture_rate = g_app.config.sample_rate;
            int decim = (int)(capture_rate / 48000.0 + 0.5);
            if (decim < 1) decim = 1;
            g_app.config.decimation = decim;
            g_app.config.sample_rate = capture_rate / decim;
            fprintf(stderr, "RTL-SDR: capture_rate=%.0f Hz → decimation=%d → effective=%.0f Hz\n",
                    capture_rate, decim, g_app.config.sample_rate);
        } else if (g_app.config.decimation <= 1) {
            /* Low sample_rate with no decimation — apply default 48 kHz / 50 */
            g_app.config.sample_rate = 48000.0;
            g_app.config.decimation  = 50;
            fprintf(stderr, "RTL-SDR: auto sample_rate=48000 Hz (capture=%d Hz, decimation=%d)\n",
                    (int)(g_app.config.sample_rate * g_app.config.decimation),
                    g_app.config.decimation);
        }
    }

    if (g_app.config.sample_rate <= g_app.config.symbol_rate * 2) {
        fprintf(stderr, "Error: Sample rate (%.0f) must be > 2x symbol rate (%.0f)\n",
                g_app.config.sample_rate, g_app.config.symbol_rate);
        return 1;
    }

    /* Setup signal handler */
    signal(SIGINT, signal_handler);
    signal(SIGTERM, signal_handler);

    /* Initialize output */
    if (output_init(&g_app.output, &g_app.config) != 0)
        return 1;

    /* Open source */
    if (source_open(&g_app.source, &g_app.config) != 0) {
        output_close(&g_app.output);
        return 1;
    }

    /* Initialize framer */
    framer_init(&g_app.framer);
    framer_set_fragment_callback(&g_app.framer, on_fragment, &g_app);
    framer_set_sync_notify(&g_app.framer, on_sync, &g_app);

    /* Set initial scramble parameters if provided */
    if (!g_app.config.auto_detect_scramble &&
        (g_app.config.scramble.wacn != 0 || g_app.config.scramble.system != 0)) {
        framer_set_scramble(&g_app.framer,
                            g_app.config.scramble.wacn,
                            g_app.config.scramble.system,
                            g_app.config.scramble.nac);
    }

    /* Initialize decoder */
    decoder_init(&g_app.decoder, &g_app.framer,
                 g_app.config.auto_detect_scramble,
                 g_app.config.verbosity);
    decoder_set_message_callback(&g_app.decoder, on_message, &g_app);

    /* Initialize demodulator (Phase 2 DQPSK - used in both modes)
     * Use the effective (post-decimation) sample rate so that filters
     * and symbol timing match what source_read actually delivers. */
    double eff_rate = g_app.config.sample_rate;  /* already effective */
    demod_init(&g_app.demod,
               eff_rate,
               g_app.config.symbol_rate,
               g_app.config.symbol_timing_gain,
               g_app.config.pll_bandwidth);
    demod_set_callback(&g_app.demod, on_dibit, &g_app);
    demod_start(&g_app.demod);

    /* Initialize trunking subsystems if in trunking mode */
    if (g_app.config.mode == MODE_TRUNK) {
        if (init_trunking(&g_app) != 0) {
            fprintf(stderr, "Error: Failed to initialize trunking\n");
            demod_stop(&g_app.demod);
            source_close(&g_app.source);
            output_close(&g_app.output);
            return 1;
        }
    } else if (g_app.config.audio_enabled) {
        /* Audio output in decode mode too (for direct traffic channel decode) */
        vocoder_init(&g_app.vocoder[0]);
        vocoder_init(&g_app.vocoder[1]);
        decoder_set_voice_callback(&g_app.decoder, on_voice, &g_app);

        const char *dev = g_app.config.audio_device[0] ? g_app.config.audio_device : NULL;
        if (audio_init(&g_app.audio, dev) == 0) {
            audio_set_volume(&g_app.audio, g_app.config.audio_volume);
            g_app.audio_active = true;
        } else {
            fprintf(stderr, "Warning: Audio output failed to initialize\n");
        }
    }

    /* Run main loop */
    int result;
    if (g_app.config.mode == MODE_TRUNK) {
        result = run_trunking(&g_app);
    } else {
        result = run_decoder(&g_app);
    }

    /* Print statistics */
    printf("\n=== Decoder Statistics ===\n");
    printf("Total samples processed: %" PRId64 "\n", g_app.total_samples);
    printf("Total dibits decoded:    %" PRId64 "\n", g_app.total_dibits);
    printf("Total fragments:         %" PRId64 "\n", g_app.total_fragments);
    printf("Total sync losses:       %" PRId64 "\n", g_app.total_sync_losses);
    printf("Total voice frames:      %" PRId64 "\n", g_app.total_voice_frames);
    if (g_app.total_samples > 0) {
        double duration = g_app.total_samples / g_app.config.sample_rate;
        printf("Duration:                %.2f seconds\n", duration);
    }
    if (g_app.config.mode == MODE_TRUNK) {
        printf("Grants seen:             %" PRId64 "\n", g_app.trunk.total_grants);
        printf("Calls followed:          %" PRId64 "\n", g_app.trunk.total_followed);
        printf("Call timeouts:           %" PRId64 "\n", g_app.trunk.total_timeouts);
    }
    if (g_app.audio_active) {
        printf("Audio underruns:         %" PRId64 "\n", g_app.audio.underrun_count);
    }
    printf("===========================\n");

    /* Cleanup */
    if (g_app.config.mode == MODE_TRUNK) {
        cleanup_trunking(&g_app);
    } else if (g_app.audio_active) {
        audio_flush(&g_app.audio);
        audio_close(&g_app.audio);
    }
    demod_stop(&g_app.demod);
    framer_free(&g_app.framer);
    source_close(&g_app.source);
    output_close(&g_app.output);

    return result;
}
