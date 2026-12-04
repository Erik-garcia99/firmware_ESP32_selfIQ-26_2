#include "roi_store.h"
#include "roi_history.h"
#include "modules/calibration/calibration_store.h"

#include <string.h>

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "nvs.h"

static const char *TAG = "SELFIQ_ROI";
static SemaphoreHandle_t s_lock;
static roi_blob_t s_blob;
static bool s_valid;

esp_err_t roi_store_lock_init(void) {
  if (s_lock) return ESP_OK;
  s_lock = xSemaphoreCreateMutex();
  return s_lock ? ESP_OK : ESP_ERR_NO_MEM;
}

esp_err_t roi_store_init(void) {
  esp_err_t err = roi_store_lock_init();
  if (err != ESP_OK) return err;

  memset(&s_blob, 0, sizeof(s_blob));
  s_valid = false;

  nvs_handle_t handle;
  roi_blob_t tmp;
  memset(&tmp, 0, sizeof(tmp));
  size_t length = sizeof(tmp);
  err = roi_history_load(&tmp, NULL);
  if (err == ESP_ERR_NVS_NOT_FOUND) {
    /* Migracion sin borrar NVS: conservar el blob legacy hasta publicar history. */
    err = nvs_open(ROI_NVS_NAMESPACE, NVS_READONLY, &handle);
    if (err != ESP_OK) return err;
    err = nvs_get_blob(handle, ROI_NVS_KEY, &tmp, &length);
    nvs_close(handle);
  }
  if (err != ESP_OK) return err;

  if (length != sizeof(tmp) || !roi_blob_verify(&tmp)) {
    ESP_LOGE(TAG, "ROI: NVS invalida (len=%u); se arranca sin zonas",
             (unsigned)length);
    return ESP_ERR_INVALID_CRC;
  }

  xSemaphoreTake(s_lock, portMAX_DELAY);
  s_blob = tmp;
  s_valid = true;
  xSemaphoreGive(s_lock);

  ESP_LOGI(TAG, "ROI: count=%u version=%lu crc=OK",
           (unsigned)s_blob.count, (unsigned long)s_blob.config_version);
  err = calibration_store_write_begin();
  if (err == ESP_OK) {
    err = roi_history_prune(&tmp);
    calibration_store_write_end();
  }
  if (err != ESP_OK)
    ESP_LOGW(TAG, "ROI_PRUNE_PENDING: %s; configuracion conservada", esp_err_to_name(err));
  return ESP_OK;
}

esp_err_t roi_store_save(const roi_def_t *rois, size_t count,
                         uint32_t config_version) {
  if (count > ROI_MAX || (count && !rois))
    return ESP_ERR_INVALID_ARG;
  if (roi_validate_set(rois, count) != ROI_OK) return ESP_ERR_INVALID_ARG;
  if (!s_lock) return ESP_ERR_INVALID_STATE;

  roi_blob_t next;
  memset(&next, 0, sizeof(next));
  next.count = (uint16_t)count;
  next.config_version = config_version;
  /* Canonicalizar padding: no confundir un replay con otro conjunto por bytes
   * de relleno del parser o del formato legacy. */
  for (size_t i = 0; i < count; ++i) {
    memcpy(next.rois[i].id, rois[i].id, ROI_ID_SIZE);
    next.rois[i].x = rois[i].x; next.rois[i].y = rois[i].y;
    next.rois[i].w = rois[i].w; next.rois[i].h = rois[i].h;
  }
  roi_blob_seal(&next);
  esp_err_t err = calibration_store_write_begin();
  if (err != ESP_OK) return err;

  /* Comparar en RAM, bajo lock, sin tocar NVS si es idéntico. */
  xSemaphoreTake(s_lock, portMAX_DELAY);
  bool same = s_valid && next.config_version == s_blob.config_version &&
              next.count == s_blob.count;
  for (size_t i = 0; same && i < count; ++i) {
    const roi_def_t *a = &next.rois[i], *b = &s_blob.rois[i];
    same = !strcmp(a->id, b->id) && a->x == b->x && a->y == b->y &&
           a->w == b->w && a->h == b->h;
  }
  bool stale = s_valid && next.config_version <= s_blob.config_version;
  xSemaphoreGive(s_lock);
  if (same) {
    err = roi_history_prune(&next);
    calibration_store_write_end();
    if (err != ESP_OK)
      ESP_LOGW(TAG, "ROI_PRUNE_PENDING: %s", esp_err_to_name(err));
    ESP_LOGI(TAG, "ROI sin cambios: count=%u version=%lu",
             (unsigned)count, (unsigned long)config_version);
    return ESP_OK;
  }
  if (stale) {
    calibration_store_write_end();
    return ESP_ERR_INVALID_STATE; /* No reutilizar la identidad de una generacion. */
  }

  /* Recolectar solo huerfanos ya descartables. El respaldo publicado sigue
   * protegido aunque falle luego la preparacion de la tercera generacion. */
  roi_blob_t current;
  if (roi_store_snapshot(&current)) {
    err = roi_history_prune(&current);
    if (err != ESP_OK) {
      calibration_store_write_end();
      return err;
    }
  }
  /* NVS fuera del mutex RAM. La guardia de escritores impide calibraciones o
   * dos roi.set concurrentes durante publicacion y recoleccion. */
  err = roi_history_save(&next);
  if (err != ESP_OK) {
    calibration_store_write_end();
    ESP_LOGE(TAG, "ROI: nvs write: %s", esp_err_to_name(err));
    return err;
  }

  xSemaphoreTake(s_lock, portMAX_DELAY);
  s_blob = next;
  s_valid = true;
  xSemaphoreGive(s_lock);
  err = roi_history_prune(&next);
  calibration_store_write_end();
  if (err != ESP_OK)
    ESP_LOGW(TAG, "ROI_PRUNE_PENDING: %s; nuevo conjunto guardado", esp_err_to_name(err));

  ESP_LOGI(TAG, "NVS guardado: %u ROI, version=%lu, crc=OK",
           (unsigned)count, (unsigned long)config_version);
  return ESP_OK;
}

bool roi_store_snapshot(roi_blob_t *out) {
  if (!out || !s_lock) return false;
  if (xSemaphoreTake(s_lock, pdMS_TO_TICKS(ROI_STORE_SNAPSHOT_TIMEOUT_MS))
      != pdTRUE)
    return false;
  bool ok = s_valid;
  if (ok) *out = s_blob;
  xSemaphoreGive(s_lock);
  return ok;
}

const roi_blob_t *roi_store_current(void) {
  /* No usar desde tareas concurrentes. Solo para arranque/diagnóstico. */
  return s_valid ? &s_blob : NULL;
}

bool roi_store_has_config(void) { return s_valid; }

bool roi_store_previous_snapshot(roi_blob_t *out) {
  return roi_history_previous(out);
}
