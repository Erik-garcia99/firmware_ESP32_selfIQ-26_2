/* Store/history unit tests model one logical namespace. Partition migration
 * itself is exercised against the real implementation in storage_runtime.c. */
#include "modules/calibration/calibration_storage.h"
esp_err_t calibration_storage_init(void) { return ESP_OK; }
esp_err_t calibration_storage_open(nvs_open_mode_t mode, nvs_handle_t *h) {
    return nvs_open(CAL_STORAGE_NAMESPACE, mode, h);
}
const char *calibration_storage_partition(void) { return NVS_DEFAULT_PART_NAME; }
