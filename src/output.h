/*
 * output.h - Message output formatting
 */

#ifndef OUTPUT_H
#define OUTPUT_H

#include <stdio.h>
#include "config.h"

/* Output context */
typedef struct {
    output_mode_t mode;
    FILE *log_file;
    bool timestamps;
    int verbosity;
} output_ctx_t;

int output_init(output_ctx_t *out, const p25p2_config_t *cfg);
void output_message(output_ctx_t *out, const char *msg, int timeslot);
void output_close(output_ctx_t *out);

#endif /* OUTPUT_H */
