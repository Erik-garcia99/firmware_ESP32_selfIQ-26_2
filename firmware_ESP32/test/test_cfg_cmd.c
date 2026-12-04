#include "modules/cfg/cfg_cmd.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

static const char *VALID =
    "{\"type\":\"cfg.set\",\"req_id\":\"req-7B-1\",\"profile\":\"high\","
    "\"interval_s\":15,\"ttl_s\":60}";

static bool parse(const char *json, cfg_set_t *out) {
    cJSON *root = cJSON_Parse(json);
    bool ok = root && cfg_cmd_parse_set(root, out);
    cJSON_Delete(root);
    return ok;
}

int main(void) {
    cfg_set_t req;
    memset(&req, 0, sizeof(req));

    assert(parse(VALID, &req));
    assert(!strcmp(req.req_id, "req-7B-1"));
    assert(req.profile == CFG_PROFILE_HIGH);
    assert(req.interval_s == 15U && req.ttl_s == 60U);

    const char *invalid[] = {
        "{}",
        "{\"type\":\"roi.set\",\"req_id\":\"r\",\"profile\":\"high\",\"interval_s\":15,\"ttl_s\":60}",
        "{\"type\":\"cfg.set\",\"req_id\":\"\",\"profile\":\"high\",\"interval_s\":15,\"ttl_s\":60}",
        "{\"type\":\"cfg.set\",\"req_id\":\"r\",\"profile\":\"racing\",\"interval_s\":15,\"ttl_s\":60}",
        "{\"type\":\"cfg.set\",\"req_id\":\"r\",\"profile\":\"high\",\"interval_s\":4,\"ttl_s\":60}",
        "{\"type\":\"cfg.set\",\"req_id\":\"r\",\"profile\":\"high\",\"interval_s\":3601,\"ttl_s\":60}",
        "{\"type\":\"cfg.set\",\"req_id\":\"r\",\"profile\":\"high\",\"interval_s\":15,\"ttl_s\":4}",
        "{\"type\":\"cfg.set\",\"req_id\":\"r\",\"profile\":\"high\",\"interval_s\":15.5,\"ttl_s\":60}",
        "{\"type\":\"cfg.set\",\"req_id\":\"r\",\"profile\":\"high\",\"interval_s\":true,\"ttl_s\":60}",
        "{\"type\":\"cfg.set\",\"req_id\":\"r\",\"profile\":\"low\",\"interval_s\":300}",
    };
    for (size_t i = 0; i < sizeof(invalid) / sizeof(invalid[0]); ++i) {
        assert(!parse(invalid[i], &req));
    }

    assert(parse("{\"type\":\"cfg.set\",\"req_id\":\"r\",\"profile\":\"base\","
                 "\"interval_s\":5,\"ttl_s\":3600}", &req));
    assert(req.profile == CFG_PROFILE_BASE && req.interval_s == 5U && req.ttl_s == 3600U);
    assert(!strcmp(cfg_profile_name(CFG_PROFILE_LOW), "low"));
    assert(!strcmp(cfg_profile_name(CFG_PROFILE_NORMAL), "normal"));

    char out[CFG_ACK_JSON_SIZE];
    assert(parse(VALID, &req));
    assert(cfg_cmd_ack_ok(out, sizeof(out), &req));
    cJSON *ack = cJSON_Parse(out);
    assert(ack);
    assert(!strcmp(cJSON_GetObjectItemCaseSensitive(ack, "type")->valuestring, "cfg_ack"));
    assert(cJSON_IsTrue(cJSON_GetObjectItemCaseSensitive(ack, "ok")));
    assert(!strcmp(cJSON_GetObjectItemCaseSensitive(ack, "profile")->valuestring, "high"));
    assert(cJSON_GetObjectItemCaseSensitive(ack, "interval_s")->valueint == 15);
    assert(cJSON_GetObjectItemCaseSensitive(ack, "ttl_s")->valueint == 60);
    cJSON_Delete(ack);

    assert(cfg_cmd_ack_error(out, sizeof(out), "req-7B-1", "invalid_payload"));
    ack = cJSON_Parse(out);
    assert(ack);
    assert(cJSON_IsFalse(cJSON_GetObjectItemCaseSensitive(ack, "ok")));
    assert(!strcmp(cJSON_GetObjectItemCaseSensitive(ack, "error")->valuestring,
                   "invalid_payload"));
    cJSON_Delete(ack);

    puts("cfg_cmd: cfg.set parse and cfg_ack OK");
    return 0;
}
