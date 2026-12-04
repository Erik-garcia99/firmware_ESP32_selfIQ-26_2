#include "cfg_cmd.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

static bool req_id_valid(const char *value) {
    if (!value)
        return false;
    size_t length = strlen(value);
    if (length < 1U || length > CFG_REQ_ID_MAX)
        return false;
    for (size_t i = 0; i < length; ++i) {
        char c = value[i];
        if (!((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') ||
              (c >= '0' && c <= '9') || c == '.' || c == '_' || c == ':' ||
              c == '-'))
            return false;
    }
    return true;
}

static bool json_u32(const cJSON *item, uint32_t *out, uint32_t minimum,
                     uint32_t maximum) {
    if (!cJSON_IsNumber(item))
        return false;
    double value = item->valuedouble;
    if (!isfinite(value) || value < (double)minimum || value > (double)maximum ||
        floor(value) != value)
        return false;
    *out = (uint32_t)value;
    return true;
}

const char *cfg_profile_name(cfg_profile_t profile) {
    switch (profile) {
    case CFG_PROFILE_HIGH: return "high";
    case CFG_PROFILE_NORMAL: return "normal";
    case CFG_PROFILE_LOW: return "low";
    case CFG_PROFILE_BASE: return "base";
    }
    return "base";
}

bool cfg_cmd_parse_set(const cJSON *root, cfg_set_t *out) {
    if (!root || !out)
        return false;

    const cJSON *type = cJSON_GetObjectItemCaseSensitive(root, "type");
    if (!cJSON_IsString(type) || strcmp(type->valuestring, "cfg.set") != 0)
        return false;

    const cJSON *req_id = cJSON_GetObjectItemCaseSensitive(root, "req_id");
    if (!cJSON_IsString(req_id) || !req_id_valid(req_id->valuestring))
        return false;
    size_t length = strlen(req_id->valuestring);
    if (length + 1U > sizeof(out->req_id))
        return false;
    memcpy(out->req_id, req_id->valuestring, length + 1U);

    const cJSON *profile = cJSON_GetObjectItemCaseSensitive(root, "profile");
    if (!cJSON_IsString(profile))
        return false;
    const char *name = profile->valuestring;
    if (!strcmp(name, "high")) out->profile = CFG_PROFILE_HIGH;
    else if (!strcmp(name, "normal")) out->profile = CFG_PROFILE_NORMAL;
    else if (!strcmp(name, "low")) out->profile = CFG_PROFILE_LOW;
    else if (!strcmp(name, "base")) out->profile = CFG_PROFILE_BASE;
    else return false;

    if (!json_u32(cJSON_GetObjectItemCaseSensitive(root, "interval_s"),
                  &out->interval_s, CFG_INTERVAL_MIN_S, CFG_INTERVAL_MAX_S))
        return false;
    if (!json_u32(cJSON_GetObjectItemCaseSensitive(root, "ttl_s"),
                  &out->ttl_s, CFG_INTERVAL_MIN_S, CFG_INTERVAL_MAX_S))
        return false;
    return true;
}

bool cfg_cmd_ack_ok(char *out, size_t out_size, const cfg_set_t *req) {
    if (!out || !out_size || !req)
        return false;
    int written = snprintf(out, out_size,
        "{\"req_id\":\"%s\",\"type\":\"cfg_ack\",\"ok\":true,"
        "\"profile\":\"%s\",\"interval_s\":%lu,\"ttl_s\":%lu}",
        req->req_id, cfg_profile_name(req->profile),
        (unsigned long)req->interval_s, (unsigned long)req->ttl_s);
    return written > 0 && (size_t)written < out_size;
}

bool cfg_cmd_ack_error(char *out, size_t out_size, const char *req_id,
                       const char *error_code) {
    if (!out || !out_size || !req_id || !error_code)
        return false;
    int written = snprintf(out, out_size,
        "{\"req_id\":\"%s\",\"type\":\"cfg_ack\",\"ok\":false,"
        "\"error\":\"%s\"}",
        req_id, error_code);
    return written > 0 && (size_t)written < out_size;
}
