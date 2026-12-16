#include "roi_history.h"

#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#include "esp_log.h"
#include "nvs.h"
#include "modules/calibration/calibration_store.h"
#include "modules/calibration/calibration_storage.h"

#define HISTORY_KEY "history"
#define HISTORY_MAGIC 0x32484951U
#define PRUNE_BATCH 40U
static const char *TAG = "ROI_HISTORY";

/* Un solo commit publica vigente + anterior. Las referencias usan claves por
 * UUID Y version: no copiar kernels ni necesitar tres generaciones a la vez.
 * El formato legacy "set" permanece legible hasta la primera publicacion. */
typedef struct {
    uint32_t magic, crc, has_previous;
    roi_blob_t current, previous;
} history_t;

static bool history_valid(history_t *h) {
    uint32_t crc = h->crc;
    h->crc = 0;
    bool ok = h->magic == HISTORY_MAGIC && h->has_previous <= 1U &&
        roi_blob_verify(&h->current) &&
        (!h->has_previous || roi_blob_verify(&h->previous)) &&
        crc == roi_crc32(h, sizeof(*h));
    h->crc = crc;
    return ok;
}

static esp_err_t read_history(history_t *h) {
    nvs_handle_t handle;
    esp_err_t err = nvs_open(ROI_NVS_NAMESPACE, NVS_READONLY, &handle);
    if (err != ESP_OK) return err;
    size_t len = sizeof(*h);
    err = nvs_get_blob(handle, HISTORY_KEY, h, &len);
    nvs_close(handle);
    if (err == ESP_OK && (len != sizeof(*h) || !history_valid(h)))
        err = ESP_ERR_INVALID_CRC;
    return err;
}

esp_err_t roi_history_load(roi_blob_t *current, roi_blob_t *previous) {
    history_t h;
    esp_err_t err = read_history(&h);
    if (err == ESP_OK) {
        *current = h.current;
        if (previous) *previous = h.previous;
    }
    return err;
}

bool roi_history_previous(roi_blob_t *previous) {
    if (!previous) return false;
    history_t h;
    if (read_history(&h) != ESP_OK || !h.has_previous) return false;
    *previous = h.previous;
    return true;
}

/* Solo reconocer nuestras claves. No eliminar formatos futuros o ajenos. */
static bool cal_key(const char *key) {
    if (strlen(key) != 9 || !strchr("dabsk", key[0])) return false;
    for (unsigned i = 1; i < 9; ++i)
        if (!strchr("0123456789abcdef", key[i])) return false;
    return true;
}

static bool belongs(const char *key, const roi_blob_t *config) {
    for (unsigned i = 0; i < config->count; ++i) {
        char expected[16];
        if (calibration_store_config_key(key[0], config->rois[i].id,
                config->config_version, expected) == ESP_OK && !strcmp(key, expected))
            return true;
    }
    return false;
}

static bool legacy_belongs(const char *key, const roi_blob_t *config) {
    for (unsigned i = 0; i < config->count; ++i) {
        char expected[16];
        snprintf(expected, sizeof(expected), "%c%08lx", key[0],
                 (unsigned long)roi_crc32(config->rois[i].id, ROI_ID_LEN));
        if (!strcmp(expected, key)) return true;
    }
    return false;
}

static esp_err_t collect(const roi_blob_t *current, const history_t *history,
                         bool keep_legacy, char keys[][16], size_t *count) {
    *count = 0;
    nvs_iterator_t it = NULL;
    esp_err_t err = nvs_entry_find(calibration_storage_partition(), CAL_STORE_NAMESPACE,
                                   NVS_TYPE_ANY, &it);
    while (err == ESP_OK) {
        nvs_entry_info_t info;
        err = nvs_entry_info(it, &info);
        if (err != ESP_OK) break;
        bool protected = belongs(info.key, current) ||
            (history->has_previous && belongs(info.key, &history->previous)) ||
            (keep_legacy && legacy_belongs(info.key, current));
        if (cal_key(info.key) && !protected) {
            if (*count == PRUNE_BATCH) break;
            memcpy(keys[(*count)++], info.key, sizeof(info.key));
        }
        err = nvs_entry_next(&it);
    }
    nvs_release_iterator(it);
    return err == ESP_ERR_NVS_NOT_FOUND ? ESP_OK : err;
}

static esp_err_t verify_absent(nvs_handle_t h, const char *key) {
    size_t len = 0;
    uint8_t byte;
    esp_err_t err = key[0] == 's' ? nvs_get_u8(h, key, &byte)
                                 : nvs_get_blob(h, key, NULL, &len);
    return err == ESP_ERR_NVS_NOT_FOUND ? ESP_OK : err == ESP_OK ? ESP_FAIL : err;
}

esp_err_t roi_history_prune(const roi_blob_t *current) {
    if (!current || !roi_blob_verify(current)) return ESP_ERR_INVALID_ARG;
    history_t history = {0};
    esp_err_t state = read_history(&history);
    if (state != ESP_OK && state != ESP_ERR_NVS_NOT_FOUND) return state;
    if (state == ESP_OK && memcmp(current, &history.current, sizeof(*current)))
        return ESP_ERR_INVALID_STATE;
    /* Liberar huerfanos heredados ANTES de migrar, protegiendo tambien las
     * claves legacy vigentes. Si la copia falla, la version vieja sigue legible. */
    esp_err_t err;
    char keys[PRUNE_BATCH][16];
    size_t count;
    for (unsigned phase = 0; phase < 2; ++phase) {
      if (phase == 1) {
        err = calibration_store_migrate_legacy(current);
        if (err != ESP_OK) return err;
      }
      do {
        err = collect(current, &history, phase == 0, keys, &count);
        if (err != ESP_OK) return err;
        nvs_handle_t h;
        err = calibration_storage_open(NVS_READWRITE, &h);
        if (err != ESP_OK) return err;
        for (size_t i = 0; i < count && err == ESP_OK; ++i) {
            err = nvs_erase_key(h, keys[i]);
            if (err == ESP_ERR_NVS_NOT_FOUND) err = ESP_OK;
        }
        if (count && err == ESP_OK) err = nvs_commit(h);
        for (size_t i = 0; i < count && err == ESP_OK; ++i)
            err = verify_absent(h, keys[i]);
        nvs_close(h);
        if (err != ESP_OK) return err;
        if (count) ESP_LOGI(TAG, "ROI_PRUNED: claves=%u", (unsigned)count);
      } while (count == PRUNE_BATCH);
    }
    if (state != ESP_OK) return ESP_OK;
    nvs_handle_t h;
    err = nvs_open(ROI_NVS_NAMESPACE, NVS_READWRITE, &h);
    if (err != ESP_OK) return err;
    err = nvs_erase_key(h, ROI_NVS_KEY);
    if (err == ESP_OK) err = nvs_commit(h);
    else if (err == ESP_ERR_NVS_NOT_FOUND) err = ESP_OK;
    nvs_close(h);
    return err;
}

esp_err_t roi_history_save(const roi_blob_t *next) {
    if (!next || !roi_blob_verify(next)) return ESP_ERR_INVALID_ARG;
    /* MQTT tambien llama a NVS: no poner tres manifiestos (~3 KiB) en su stack. */
    history_t old;
    history_t *h = calloc(1, sizeof(*h));
    if (!h) return ESP_ERR_NO_MEM;
    esp_err_t err = read_history(&old);
    if (err != ESP_OK && err != ESP_ERR_NVS_NOT_FOUND) goto done;
    bool have_current = roi_store_snapshot(&h->previous);
    if (err == ESP_OK && (!have_current ||
        memcmp(&old.current, &h->previous, sizeof(h->previous)))) {
        err = ESP_ERR_INVALID_STATE;
        goto done;
    }
    h->magic = HISTORY_MAGIC;
    h->current = *next;
    h->has_previous = have_current;
    h->crc = roi_crc32(h, sizeof(*h));
    nvs_handle_t handle;
    err = nvs_open(ROI_NVS_NAMESPACE, NVS_READWRITE, &handle);
    if (err != ESP_OK) goto done;
    err = nvs_set_blob(handle, HISTORY_KEY, h, sizeof(*h));
    if (err == ESP_OK) err = nvs_commit(handle);
    nvs_close(handle);
    if (err != ESP_OK) goto done;
    err = read_history(&old);
    if (err == ESP_OK && memcmp(h, &old, sizeof(*h))) err = ESP_ERR_INVALID_CRC;
    if (err != ESP_OK) goto done; /* No recolectar ante resultado incierto. */
    ESP_LOGI(TAG, "ROI_RETAINED: vigente=%lu anterior=%lu",
             (unsigned long)next->config_version,
             (unsigned long)(have_current ? h->previous.config_version : 0));
done:
    free(h);
    return err;
}
