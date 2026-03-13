/*
 * output.c - Message output formatting and logging
 */

#include "output.h"
#include <stdio.h>
#include <time.h>
#include <string.h>

int output_init(output_ctx_t *out, const p25p2_config_t *cfg)
{
    memset(out, 0, sizeof(output_ctx_t));
    out->mode = cfg->output_mode;
    out->timestamps = cfg->output_timestamps;
    out->verbosity = cfg->verbosity;

    if (cfg->output_mode == OUTPUT_FILE || cfg->output_mode == OUTPUT_BOTH) {
        if (cfg->output_file[0] == '\0') {
            fprintf(stderr, "Error: Output file not specified\n");
            return -1;
        }

        out->log_file = fopen(cfg->output_file, "a");
        if (!out->log_file) {
            fprintf(stderr, "Error: Cannot open output file: %s\n", cfg->output_file);
            return -1;
        }
    }

    return 0;
}

void output_message(output_ctx_t *out, const char *msg, int timeslot)
{
    char timestamp[32] = "";

    if (out->timestamps) {
        time_t now = time(NULL);
        struct tm *tm = localtime(&now);
        strftime(timestamp, sizeof(timestamp), "%H:%M:%S ", tm);
    }

    char prefix[16] = "";
    if (timeslot >= 0)
        snprintf(prefix, sizeof(prefix), "[TS%d] ", timeslot + 1);

    if (out->mode == OUTPUT_CONSOLE || out->mode == OUTPUT_BOTH) {
        printf("%s%s%s\n", timestamp, prefix, msg);
        fflush(stdout);
    }

    if ((out->mode == OUTPUT_FILE || out->mode == OUTPUT_BOTH) && out->log_file) {
        fprintf(out->log_file, "%s%s%s\n", timestamp, prefix, msg);
        fflush(out->log_file);
    }
}

void output_close(output_ctx_t *out)
{
    if (out->log_file) {
        fclose(out->log_file);
        out->log_file = NULL;
    }
}
