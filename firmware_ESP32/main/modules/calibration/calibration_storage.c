#include "calibration_storage.h"

#include <stdbool.h>
#include <stdlib.h>
#include <string.h>
#include "esp_log.h"
#include "nvs_flash.h"

static const char *TAG = "SELFIQ_CAL_NVS";
static bool ready;

/* Only blob records and u8 bank selectors belong to selfiq_cal. Refuse unknown
 * types rather than silently publishing an incomplete migration. */
static esp_err_t copy_entry(nvs_handle_t source, nvs_handle_t target,
                             const nvs_entry_info_t *info) {
    esp_err_t err;
    if (info->type == NVS_TYPE_U8) {
        uint8_t value, check;
        err = nvs_get_u8(source, info->key, &value);
        if (err == ESP_OK) err = nvs_set_u8(target, info->key, value);
        if (err == ESP_OK) err = nvs_commit(target);
        if (err == ESP_OK) err = nvs_get_u8(target, info->key, &check);
        return err == ESP_OK && value != check ? ESP_ERR_INVALID_CRC : err;
    }
    if (info->type != NVS_TYPE_BLOB) return ESP_ERR_INVALID_STATE;
    size_t len = 0;
    err = nvs_get_blob(source, info->key, NULL, &len);
    if (err != ESP_OK) return err;
    if (!len) return ESP_ERR_INVALID_SIZE;
    uint8_t *data = malloc(len), *check = malloc(len);
    if (!data || !check) {
        free(data); free(check);
        return ESP_ERR_NO_MEM;
    }
    err = nvs_get_blob(source, info->key, data, &len);
    if (err == ESP_OK) err = nvs_set_blob(target, info->key, data, len);
    if (err == ESP_OK) err = nvs_commit(target);
    size_t check_len = len;
    if (err == ESP_OK) err = nvs_get_blob(target, info->key, check, &check_len);
    if (err == ESP_OK && (len != check_len || memcmp(data, check, len)))
        err = ESP_ERR_INVALID_CRC;
    free(data); free(check);
    return err;
}

static esp_err_t migrate(void) {
    nvs_handle_t meta;
    esp_err_t err = nvs_open_from_partition(CAL_STORAGE_PARTITION,
                                            "cal_migration", NVS_READWRITE, &meta);
    if (err != ESP_OK) return err;
    uint8_t complete = 0;
    err = nvs_get_u8(meta, "complete", &complete);
    if (err == ESP_OK) {
        nvs_close(meta);
        return complete == 1 ? ESP_OK : ESP_ERR_INVALID_STATE;
    }
    if (err != ESP_ERR_NVS_NOT_FOUND) {
        nvs_close(meta);
        return err;
    }

    nvs_handle_t source;
    err = nvs_open(CAL_STORAGE_NAMESPACE, NVS_READONLY, &source);
    if (err == ESP_OK) {
        nvs_handle_t target;
        err = nvs_open_from_partition(CAL_STORAGE_PARTITION,
                                      CAL_STORAGE_NAMESPACE, NVS_READWRITE, &target);
        if (err == ESP_OK) {
            nvs_iterator_t it = NULL;
            esp_err_t walk = nvs_entry_find(NVS_DEFAULT_PART_NAME,
                                            CAL_STORAGE_NAMESPACE, NVS_TYPE_ANY, &it);
            while (walk == ESP_OK) {
                nvs_entry_info_t info;
                err = nvs_entry_info(it, &info);
                if (err != ESP_OK) break;
                err = copy_entry(source, target, &info);
                if (err != ESP_OK) break;
                walk = nvs_entry_next(&it);
            }
            nvs_release_iterator(it);
            if (err == ESP_OK && walk != ESP_ERR_NVS_NOT_FOUND) err = walk;
            nvs_close(target);
        }
        nvs_close(source);
    } else if (err == ESP_ERR_NVS_NOT_FOUND) {
        err = ESP_OK; /* Fresh node: nothing to migrate. */
    }
    /* Publication marker is outside the erasable calibration namespace.
     * Before it is committed, a reboot retries from the unchanged source.
     * Afterwards, a wipe/cancel must never resurrect the legacy backup. */
    if (err == ESP_OK) err = nvs_set_u8(meta, "complete", 1);
    if (err == ESP_OK) err = nvs_commit(meta);
    if (err == ESP_OK) err = nvs_get_u8(meta, "complete", &complete);
    if (err == ESP_OK && complete != 1) err = ESP_ERR_INVALID_CRC;
    nvs_close(meta);
    return err;
}

esp_err_t calibration_storage_init(void) {
    if (ready) return ESP_OK;
    esp_err_t err = nvs_flash_init_partition(CAL_STORAGE_PARTITION);
    if (err == ESP_OK) err = migrate();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Particion %s no disponible: %s; sin borrado ni fallback",
                 CAL_STORAGE_PARTITION, esp_err_to_name(err));
        return err;
    }
    ready = true;
    nvs_stats_t stats;
    if (nvs_get_stats(CAL_STORAGE_PARTITION, &stats) == ESP_OK)
        ESP_LOGI(TAG, "%s lista: usadas=%u libres=%u disponibles=%u; origen conservado",
                 CAL_STORAGE_PARTITION, (unsigned)stats.used_entries,
                 (unsigned)stats.free_entries, (unsigned)stats.available_entries);
    return ESP_OK;
}

esp_err_t calibration_storage_open(nvs_open_mode_t mode, nvs_handle_t *handle) {
    /* No implicit migration from camera/MQTT tasks. Startup must have finished. */
    if (!ready) return ESP_ERR_INVALID_STATE;
    return nvs_open_from_partition(CAL_STORAGE_PARTITION, CAL_STORAGE_NAMESPACE,
                                   mode, handle);
}

const char *calibration_storage_partition(void) {
    return CAL_STORAGE_PARTITION;
}
