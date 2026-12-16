#ifndef SELFIQ_CALIBRATION_STORAGE_H
#define SELFIQ_CALIBRATION_STORAGE_H

#include "nvs.h"
#include "calibration_store.h"

#define CAL_STORAGE_PARTITION "nvs_cal"
#define CAL_STORAGE_NAMESPACE CAL_STORE_NAMESPACE

/* Initialize/migrate before starting tasks. Never erase either partition.
 * The source namespace remains as a backup, but is never read after migration.
 * A missing/corrupt destination is an error, not a fallback to the small NVS. */
esp_err_t calibration_storage_init(void);
esp_err_t calibration_storage_open(nvs_open_mode_t mode, nvs_handle_t *handle);
const char *calibration_storage_partition(void);

#endif
