#ifndef SELFIQ_ROI_HISTORY_H
#define SELFIQ_ROI_HISTORY_H

#include "roi_store.h"

/* Interno: el llamador mantiene calibration_store_write_begin hasta publicar RAM.
 * history es un unico blob NVS con ambas configuraciones y CRC. Las claves de
 * calibracion incluyen UUID y version: no se duplican kernels para respaldarlos.
 * No existe restauracion automatica: una calibracion vieja no autoriza medir. */
esp_err_t roi_history_load(roi_blob_t *current, roi_blob_t *previous);
esp_err_t roi_history_save(const roi_blob_t *next);
esp_err_t roi_history_prune(const roi_blob_t *current);
bool roi_history_previous(roi_blob_t *previous);

#endif
