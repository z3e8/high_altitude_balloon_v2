#ifndef HAB_PROTOCOL_H
#define HAB_PROTOCOL_H

#include <stddef.h>

#include "hab_types.h"

// map state enum to short text label
const char *hab_state_name(hab_state_t state);
// csv header used by sd logs
const char *hab_sd_csv_header(void);
// build compact lora csv payload
int hab_format_lora_csv(const hab_runtime_t *runtime, char *buffer, size_t buffer_size);
// build full sd csv log line
int hab_format_sd_csv(const hab_runtime_t *runtime, char *buffer, size_t buffer_size);

#endif
