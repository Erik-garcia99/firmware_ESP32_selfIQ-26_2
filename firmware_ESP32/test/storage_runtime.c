/* Real partition migration with isolated, durable/faultable fake NVS.
 * Include the implementation to simulate power cycles of its RAM-only flag. */
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "../main/modules/calibration/calibration_storage.c"

#define MAX_ITEMS 32
#define SPACE_ERROR 0x1105
typedef struct {
    char key[16];
    nvs_type_t type;
    size_t len;
    uint8_t *data;
} entry_t;
static entry_t durable[5][MAX_ITEMS], pending[5];
static bool partition_missing, bad_readback, enum_error, source_read_error;
static const char *set_failure, *commit_failure;
static size_t target_capacity = 512U * 1024U;
static unsigned migration_writes;

static entry_t *lookup(int h, const char *key) {
    for (unsigned i = 0; i < MAX_ITEMS; ++i)
        if (durable[h][i].data && !strcmp(durable[h][i].key, key))
            return &durable[h][i];
    return NULL;
}
static void clear(entry_t *e) { free(e->data); memset(e, 0, sizeof(*e)); }
static void reboot(void) {
    ready = false;
    for (unsigned h = 0; h < 5; ++h) clear(&pending[h]);
}
static void reset(void) {
    reboot();
    for (unsigned h = 0; h < 5; ++h)
        for (unsigned i = 0; i < MAX_ITEMS; ++i) clear(&durable[h][i]);
    partition_missing = bad_readback = enum_error = source_read_error = false;
    set_failure = commit_failure = NULL;
    target_capacity = 512U * 1024U;
    migration_writes = 0;
}
static void seed(int h, const char *key, nvs_type_t type, const void *data, size_t len) {
    entry_t *e = lookup(h, key);
    if (!e) for (unsigned i = 0; i < MAX_ITEMS; ++i)
        if (!durable[h][i].data) { e = &durable[h][i]; break; }
    assert(e);
    clear(e);
    snprintf(e->key, sizeof(e->key), "%s", key);
    e->type = type; e->len = len; e->data = malloc(len);
    assert(e->data); memcpy(e->data, data, len);
}
esp_err_t nvs_flash_init_partition(const char *part) {
    assert(!strcmp(part, CAL_STORAGE_PARTITION));
    return partition_missing ? ESP_ERR_NVS_NOT_FOUND : ESP_OK;
}
esp_err_t nvs_open(const char *ns, int mode, nvs_handle_t *h) {
    assert(!strcmp(ns, CAL_STORAGE_NAMESPACE) && mode == NVS_READONLY);
    *h = 1;
    for (unsigned i = 0; i < MAX_ITEMS; ++i)
        if (durable[1][i].data) return ESP_OK;
    return ESP_ERR_NVS_NOT_FOUND;
}
esp_err_t nvs_open_from_partition(const char *part, const char *ns,
                                  nvs_open_mode_t mode, nvs_handle_t *h) {
    (void)mode; assert(!strcmp(part, CAL_STORAGE_PARTITION));
    if (!strcmp(ns, CAL_STORAGE_NAMESPACE)) *h = 2;
    else { assert(!strcmp(ns, "cal_migration")); *h = 3; }
    return ESP_OK;
}
void nvs_close(nvs_handle_t h) { clear(&pending[h]); }
esp_err_t nvs_get_blob(nvs_handle_t h, const char *key, void *data, size_t *len) {
    if (h == 1 && source_read_error) return ESP_ERR_NVS_NOT_FOUND;
    entry_t *e = lookup(h, key);
    if (!e) return ESP_ERR_NVS_NOT_FOUND;
    assert(e->type == NVS_TYPE_BLOB);
    if (!data) { *len = e->len; return ESP_OK; }
    if (*len < e->len) return ESP_ERR_INVALID_SIZE;
    memcpy(data, e->data, e->len); *len = e->len;
    if (h == 2 && bad_readback) ((uint8_t *)data)[0] ^= 1;
    return ESP_OK;
}
static esp_err_t stage(int h, const char *key, nvs_type_t type,
                        const void *data, size_t len) {
    assert(h != 1); /* Migration must NEVER mutate its backup. */
    if (set_failure && !strcmp(key, set_failure)) return SPACE_ERROR;
    size_t used = 0;
    for (unsigned i = 0; i < MAX_ITEMS; ++i) used += durable[h][i].len;
    /* Model copy-on-write: the old blob still occupies space during update. */
    if (h == 2 && used + len > target_capacity) return SPACE_ERROR;
    clear(&pending[h]);
    pending[h].data = malloc(len); assert(pending[h].data);
    memcpy(pending[h].data, data, len);
    snprintf(pending[h].key, sizeof(pending[h].key), "%s", key);
    pending[h].type = type; pending[h].len = len;
    ++migration_writes;
    return ESP_OK;
}
esp_err_t nvs_set_blob(nvs_handle_t h, const char *key, const void *data, size_t len) {
    return stage(h, key, NVS_TYPE_BLOB, data, len);
}
esp_err_t nvs_get_u8(nvs_handle_t h, const char *key, uint8_t *out) {
    entry_t *e = lookup(h, key);
    if (!e) return ESP_ERR_NVS_NOT_FOUND;
    assert(e->type == NVS_TYPE_U8);
    *out = e->data[0]; return ESP_OK;
}
esp_err_t nvs_set_u8(nvs_handle_t h, const char *key, uint8_t value) {
    return stage(h, key, NVS_TYPE_U8, &value, 1);
}
esp_err_t nvs_commit(nvs_handle_t h) {
    if (commit_failure && !strcmp(pending[h].key, commit_failure)) return ESP_FAIL;
    if (pending[h].data)
        seed(h, pending[h].key, pending[h].type, pending[h].data, pending[h].len);
    clear(&pending[h]);
    return ESP_OK;
}
esp_err_t nvs_get_stats(const char *part, nvs_stats_t *stats) {
    assert(!strcmp(part, CAL_STORAGE_PARTITION));
    memset(stats, 0, sizeof(*stats)); stats->total_entries = 16000;
    return ESP_OK;
}
struct nvs_opaque_iterator_t { unsigned index; };
esp_err_t nvs_entry_find(const char *part, const char *ns, nvs_type_t type,
                          nvs_iterator_t *out) {
    assert(!strcmp(part, NVS_DEFAULT_PART_NAME));
    assert(!strcmp(ns, CAL_STORAGE_NAMESPACE) && type == NVS_TYPE_ANY);
    *out = NULL;
    if (enum_error) return ESP_FAIL;
    for (unsigned i = 0; i < MAX_ITEMS; ++i) if (durable[1][i].data) {
        *out = malloc(sizeof(**out)); assert(*out); (*out)->index = i;
        return ESP_OK;
    }
    return ESP_ERR_NVS_NOT_FOUND;
}
esp_err_t nvs_entry_next(nvs_iterator_t *it) {
    for (unsigned i = (*it)->index + 1; i < MAX_ITEMS; ++i)
        if (durable[1][i].data) { (*it)->index = i; return ESP_OK; }
    return ESP_ERR_NVS_NOT_FOUND;
}
esp_err_t nvs_entry_info(nvs_iterator_t it, nvs_entry_info_t *info) {
    entry_t *e = &durable[1][it->index];
    memset(info, 0, sizeof(*info)); memcpy(info->key, e->key, sizeof(info->key));
    info->type = e->type; return ESP_OK;
}
void nvs_release_iterator(nvs_iterator_t it) { free(it); }

static void legacy(void) {
    static uint8_t kernel[5278];
    memset(kernel, 0x52, sizeof(kernel));
    seed(1, "k12345678", NVS_TYPE_BLOB, kernel, sizeof(kernel));
    uint8_t selector = 1;
    seed(1, "s12345678", NVS_TYPE_U8, &selector, 1);
    seed(4, "wifi", NVS_TYPE_BLOB, "unchanged", 10);
}
static void expect_copy(void) {
    assert(calibration_storage_init() == ESP_OK);
    assert(ready && lookup(3, "complete"));
    assert(lookup(1, "k12345678")->len == 5278);
    assert(lookup(2, "k12345678")->len == 5278);
    assert(!memcmp(lookup(1, "k12345678")->data,
                   lookup(2, "k12345678")->data, 5278));
    assert(lookup(2, "s12345678")->data[0] == 1);
    assert(!strcmp((char *)lookup(4, "wifi")->data, "unchanged"));
}
int main(void) {
    nvs_handle_t h;
    reset(); legacy();
    assert(calibration_storage_open(NVS_READWRITE, &h) == ESP_ERR_INVALID_STATE);
    expect_copy();
    unsigned writes = migration_writes;
    reboot(); expect_copy(); assert(migration_writes == writes);
    /* Successful migration is authoritative, even after an explicit wipe.
     * No stale backup is resurrected after a reboot. */
    for (unsigned i = 0; i < MAX_ITEMS; ++i) clear(&durable[2][i]);
    reboot(); assert(calibration_storage_init() == ESP_OK);
    assert(!lookup(2, "k12345678") && lookup(1, "k12345678"));
    assert(calibration_storage_open(NVS_READWRITE, &h) == ESP_OK && h == 2);

    reset(); legacy(); set_failure = "s12345678";
    assert(calibration_storage_init() == SPACE_ERROR && !ready);
    assert(!lookup(3, "complete"));
    reboot(); set_failure = NULL; expect_copy(); /* Partial copy resumes. */

    reset(); legacy(); commit_failure = "complete";
    assert(calibration_storage_init() == ESP_FAIL && !ready);
    assert(!lookup(3, "complete"));
    reboot(); commit_failure = NULL; expect_copy();

    reset(); legacy(); commit_failure = "k12345678";
    assert(calibration_storage_init() == ESP_FAIL && !ready);
    reboot(); commit_failure = NULL; expect_copy();

    reset(); legacy(); bad_readback = true;
    assert(calibration_storage_init() == ESP_ERR_INVALID_CRC && !ready);
    assert(!lookup(3, "complete"));
    reboot(); bad_readback = false; expect_copy();

    reset(); legacy(); source_read_error = true;
    assert(calibration_storage_init() == ESP_ERR_NVS_NOT_FOUND && !ready);
    assert(!lookup(3, "complete")); /* Missing record is not end-of-enumeration. */
    source_read_error = false; reboot(); expect_copy();

    reset(); legacy(); enum_error = true;
    assert(calibration_storage_init() == ESP_FAIL && !ready);
    enum_error = false; reboot(); expect_copy();

    reset(); legacy(); partition_missing = true;
    assert(calibration_storage_init() != ESP_OK && !ready);
    assert(!lookup(3, "complete") && lookup(1, "k12345678"));
    partition_missing = false; reboot(); expect_copy();

    reset(); legacy(); target_capacity = 1000;
    assert(calibration_storage_init() == SPACE_ERROR && !ready);
    assert(!lookup(3, "complete"));
    target_capacity = 512U * 1024U; reboot(); expect_copy();

    reset(); legacy();
    lookup(1, "k12345678")->type = NVS_TYPE_ANY;
    assert(calibration_storage_init() == ESP_ERR_INVALID_STATE && !ready);
    assert(!lookup(3, "complete"));

    reset(); /* No legacy calibration, fresh partition. */
    assert(calibration_storage_init() == ESP_OK);
    assert(lookup(3, "complete"));
    assert(calibration_storage_open(NVS_READWRITE, &h) == ESP_OK && h == 2);
    /* Eight maximum-sized kernels + a copy-on-write update fit in 512 KiB. */
    uint8_t large[16500] = {0};
    for (unsigned i = 0; i < 8; ++i) {
        char key[16]; snprintf(key, sizeof(key), "k%08x", i);
        assert(nvs_set_blob(h, key, large, sizeof(large)) == ESP_OK);
        assert(nvs_commit(h) == ESP_OK);
    }
    assert(nvs_set_blob(h, "k00000000", large, sizeof(large)) == ESP_OK);
    assert(nvs_commit(h) == ESP_OK);
    reset();
    puts("PASS: calibration partition migration, isolation and recovery");
    return 0;
}
