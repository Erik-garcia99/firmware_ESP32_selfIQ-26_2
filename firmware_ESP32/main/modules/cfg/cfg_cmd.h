#ifndef SELFIQ_CFG_CMD_H
#define SELFIQ_CFG_CMD_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "cJSON.h"

/* Fase 7B: contrato de `cfg.set` (backend -> RPi -> MQTT -> shelf_cam).
 * Parser puro, sin NVS ni MQTT: se prueba en host con cJSON. */
#define CFG_REQ_ID_MAX 64U
#define CFG_REQ_ID_SIZE (CFG_REQ_ID_MAX + 1U)
#define CFG_ACK_JSON_SIZE 224U
#define CFG_INTERVAL_MIN_S 5U
#define CFG_INTERVAL_MAX_S 3600U

typedef enum {
    CFG_PROFILE_BASE = 0,
    CFG_PROFILE_HIGH = 1,
    CFG_PROFILE_NORMAL = 2,
    CFG_PROFILE_LOW = 3,
} cfg_profile_t;

typedef struct {
    char req_id[CFG_REQ_ID_SIZE];
    cfg_profile_t profile;
    uint32_t interval_s;
    uint32_t ttl_s;
} cfg_set_t;

const char *cfg_profile_name(cfg_profile_t profile);

/* Valida type, req_id, profile e intervalos. No publica ni cambia estado. */
bool cfg_cmd_parse_set(const cJSON *root, cfg_set_t *out);

bool cfg_cmd_ack_ok(char *out, size_t out_size, const cfg_set_t *req);
bool cfg_cmd_ack_error(char *out, size_t out_size, const char *req_id,
                       const char *error_code);

#endif
