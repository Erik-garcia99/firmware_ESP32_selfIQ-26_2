#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "nvs.h"
#include "modules/roi/roi_store.h"
#include "modules/calibration/calibration_store.h"
#include "stubs/calibration_storage_stub.c"

#define KEYS 256
#define SPACE_ERROR 0x1105
typedef struct {
    int ns;
    char key[16];
    uint8_t *data, *pending;
    size_t len, pending_len;
    bool occupied, staged, removed, byte, pending_byte;
} item_t;
static item_t items[KEYS];
static size_t capacity = 24576;
static char fail_set[16], fail_commit[16], corrupt_read[16];
static bool fail_erase, fail_enum, test_reentry, corrupt_after_write, erase_noop;
static unsigned writes;
static int mutex;

void *xSemaphoreCreateMutex(void) { return &mutex; }
int xSemaphoreTake(void *h, unsigned timeout) {
    (void)timeout; assert(h == &mutex && !mutex); mutex = 1; return 1;
}
int xSemaphoreGive(void *h) { assert(h == &mutex && mutex); mutex = 0; return 1; }

static int ns_id(const char *ns) {
    if (!strcmp(ns, "selfiq_roi")) return 1;
    if (!strcmp(ns, "selfiq_cal")) return 2;
    if (!strcmp(ns, "selfiq_cfg")) return 3;
    if (!strcmp(ns, "selfiq_node")) return 4;
    assert(!"unexpected namespace"); return 0;
}
static item_t *find(int ns, const char *key, bool create) {
    for (unsigned i = 0; i < KEYS; ++i)
        if (items[i].occupied && items[i].ns == ns && !strcmp(items[i].key, key))
            return &items[i];
    if (create) for (unsigned i = 0; i < KEYS; ++i) if (!items[i].occupied) {
        items[i].occupied = true; items[i].ns = ns;
        snprintf(items[i].key, 16, "%s", key);
        return &items[i];
    }
    return NULL;
}
static size_t used(void) {
    size_t total = 0;
    for (unsigned i = 0; i < KEYS; ++i) if (items[i].occupied) {
        item_t *p = &items[i];
        if (p->staged && p->removed) continue;
        total += (p->staged ? p->pending_len : p->len) + 32;
    }
    return total;
}
int nvs_open(const char *ns, int mode, nvs_handle_t *h) {
    (void)mode; *h = ns_id(ns); return ESP_OK;
}
void nvs_close(nvs_handle_t h) {
    for (unsigned i = 0; i < KEYS; ++i) if (items[i].occupied && items[i].ns == h) {
        item_t *p = &items[i];
        free(p->pending); p->pending = NULL; p->staged = false;
        if (!p->data) memset(p, 0, sizeof(*p));
    }
}
int nvs_get_blob(nvs_handle_t h, const char *key, void *dst, size_t *len) {
    item_t *p = find(h, key, false);
    if (!p || (p->staged && p->removed)) return ESP_ERR_NVS_NOT_FOUND;
    bool byte = p->staged ? p->pending_byte : p->byte;
    assert(!byte);
    const uint8_t *data = p->staged ? p->pending : p->data;
    size_t size = p->staged ? p->pending_len : p->len;
    if (!data) return ESP_ERR_NVS_NOT_FOUND;
    if (!dst) { *len = size; return ESP_OK; }
    if (*len < size) return ESP_ERR_INVALID_SIZE;
    memcpy(dst, data, size); *len = size;
    if (!strcmp(key, corrupt_read) && size) ((uint8_t *)dst)[0] ^= 1;
    return ESP_OK;
}
static int stage(nvs_handle_t h, const char *key, const void *data, size_t len, bool byte) {
    if (!strcmp(key, fail_set)) return SPACE_ERROR;
    item_t *p = find(h, key, true);
    if (!p) return SPACE_ERROR;
    uint8_t *copy = malloc(len);
    assert(copy); memcpy(copy, data, len);
    free(p->pending); p->pending = copy; p->pending_len = len;
    p->staged = true; p->removed = false; p->pending_byte = byte;
    ++writes;
    if (used() > capacity) {
        free(p->pending); p->pending = NULL; p->staged = false;
        if (!p->data) memset(p, 0, sizeof(*p));
        return SPACE_ERROR;
    }
    if (test_reentry) {
        assert(calibration_store_revision() & 1U);
        assert(roi_store_save(NULL, 0, 999) == ESP_ERR_INVALID_STATE);
        assert(calibration_store_save_draft(NULL) == ESP_ERR_INVALID_STATE);
        assert(calibration_store_save_kernel_ref(NULL) == ESP_ERR_INVALID_STATE);
        assert(calibration_store_drop_kernel_ref("invalid") == ESP_ERR_INVALID_STATE);
        assert(calibration_store_cancel("invalid", "invalid") == ESP_ERR_INVALID_STATE);
        assert(calibration_store_set_kernel_full_pixels("invalid", 1, 1, 1) == ESP_ERR_INVALID_STATE);
    }
    return ESP_OK;
}
int nvs_set_blob(nvs_handle_t h, const char *key, const void *data, size_t len) {
    return stage(h, key, data, len, false);
}
int nvs_set_u8(nvs_handle_t h, const char *key, uint8_t value) {
    return stage(h, key, &value, 1, true);
}
int nvs_get_u8(nvs_handle_t h, const char *key, uint8_t *out) {
    item_t *p = find(h, key, false);
    if (!p || (p->staged && p->removed)) return ESP_ERR_NVS_NOT_FOUND;
    assert(p->staged ? p->pending_byte : p->byte);
    *out = p->staged ? p->pending[0] : p->data[0];
    return ESP_OK;
}
int nvs_commit(nvs_handle_t h) {
    for (unsigned i = 0; i < KEYS; ++i)
        if (items[i].occupied && items[i].ns == h && items[i].staged &&
            !strcmp(items[i].key, fail_commit)) return ESP_FAIL;
    for (unsigned i = 0; i < KEYS; ++i) {
        item_t *p = &items[i];
        if (!p->occupied || p->ns != h || !p->staged) continue;
        free(p->data);
        if (p->removed) {
            free(p->pending); memset(p, 0, sizeof(*p));
        } else {
            p->data = p->pending; p->len = p->pending_len; p->byte = p->pending_byte;
            p->pending = NULL; p->staged = false;
            if (corrupt_after_write && !strcmp(p->key, "history"))
                strcpy(corrupt_read, "history");
        }
    }
    return ESP_OK;
}
int nvs_erase_key(nvs_handle_t h, const char *key) {
    if (fail_erase) return ESP_FAIL;
    if (erase_noop) return ESP_OK;
    item_t *p = find(h, key, false);
    if (!p) return ESP_ERR_NVS_NOT_FOUND;
    p->staged = p->removed = true;
    return ESP_OK;
}
int nvs_erase_all(nvs_handle_t h) {
    for (unsigned i = 0; i < KEYS; ++i)
        if (items[i].occupied && items[i].ns == h) {
            int err = nvs_erase_key(h, items[i].key);
            if (err != ESP_OK) return err;
        }
    return ESP_OK;
}
struct nvs_opaque_iterator_t { unsigned index; int ns; };
int nvs_entry_find(const char *part, const char *ns, nvs_type_t type, nvs_iterator_t *out) {
    (void)type; assert(!strcmp(part, "nvs")); *out = NULL;
    for (unsigned i = 0; i < KEYS; ++i) if (items[i].occupied && items[i].ns == ns_id(ns)) {
        *out = malloc(sizeof(**out)); assert(*out);
        (*out)->index = i; (*out)->ns = ns_id(ns); return ESP_OK;
    }
    return ESP_ERR_NVS_NOT_FOUND;
}
int nvs_entry_next(nvs_iterator_t *it) {
    for (unsigned i = (*it)->index + 1; i < KEYS; ++i)
        if (items[i].occupied && items[i].ns == (*it)->ns) {
            (*it)->index = i; return ESP_OK;
        }
    return ESP_ERR_NVS_NOT_FOUND;
}
int nvs_entry_info(nvs_iterator_t it, nvs_entry_info_t *out) {
    if (fail_enum) return ESP_FAIL;
    memset(out, 0, sizeof(*out)); memcpy(out->key, items[it->index].key, 16);
    return ESP_OK;
}
void nvs_release_iterator(nvs_iterator_t it) { free(it); }
int nvs_get_stats(const char *part, nvs_stats_t *stats) {
    (void)part; memset(stats, 0, sizeof(*stats)); return ESP_OK;
}
static void reset(void) {
    for (unsigned i = 0; i < KEYS; ++i) { free(items[i].data); free(items[i].pending); }
    memset(items, 0, sizeof(items)); capacity = 24576;
    fail_set[0] = fail_commit[0] = corrupt_read[0] = 0;
    fail_erase = fail_enum = test_reentry = corrupt_after_write = erase_noop = false;
    assert(roi_store_init() == ESP_ERR_NVS_NOT_FOUND);
}
static roi_def_t zone(unsigned id) {
    roi_def_t roi = {0};
    snprintf(roi.id, sizeof(roi.id), "%08x-1111-4111-8111-111111111111", id);
    roi.w = roi.h = .3f; return roi;
}
static void saved(unsigned version, unsigned id) {
    roi_def_t roi = zone(id);
    assert(roi_store_save(&roi, 1, version) == ESP_OK);
}
static void expect(unsigned active, unsigned previous) {
    roi_blob_t config;
    assert(roi_store_snapshot(&config) && config.config_version == active);
    bool present = roi_store_previous_snapshot(&config);
    assert(present == (previous != 0));
    if (present) assert(config.config_version == previous);
}
static void calibrate(unsigned id, unsigned config, uint8_t fill) {
    roi_def_t roi = zone(id);
    cal_store_reference_t ref = {0};
    memcpy(ref.roi_id, roi.id, sizeof(ref.roi_id));
    strcpy(ref.calibration_id, "11111111-1111-4111-8111-111111111111");
    strcpy(ref.capture_id, "22222222-2222-4222-8222-222222222222");
    memset(ref.context_hash, 'a', 64);
    ref.config_version = config; ref.calibration_version = config;
    cal_descriptor_t descriptor = {0};
    descriptor.grid_side = 8; descriptor.cell_count = 64;
    memset(descriptor.cells, 10, 64); ref.descriptor = &descriptor;
    assert(calibration_store_save_draft(&ref) == ESP_OK);
    ref.kind = CAL_STORE_FULL;
    strcpy(ref.capture_id, "33333333-3333-4333-8333-333333333333");
    memset(descriptor.cells, 150, 64);
    assert(calibration_store_save_draft(&ref) == ESP_OK);
    assert(calibration_store_commit(roi.id, ref.calibration_id,
        "22222222-2222-4222-8222-222222222222", ref.capture_id) == ESP_OK);
    uint8_t tiles[4800]; memset(tiles, fill, sizeof(tiles));
    cal_kernel_ref_t kernel = {0};
    strcpy(kernel.roi_id, roi.id);
    kernel.config_version = config; kernel.calibration_version = config;
    kernel.rect[2] = kernel.rect[3] = 100;
    kernel.tile_count = 280; kernel.guard_count = 20;
    kernel.tiles = tiles; kernel.tiles_bytes = sizeof(tiles);
    assert(calibration_store_save_kernel_ref(&kernel) == ESP_OK);
}
static void put(int ns, const char *key, const void *data, size_t len) {
    assert(nvs_set_blob(ns, key, data, len) == ESP_OK);
    assert(nvs_commit(ns) == ESP_OK);
}
static void seeded(void) {
    reset(); saved(1, 1); calibrate(1, 1, 51);
    saved(2, 2); calibrate(2, 2, 52); expect(2, 1);
}
static bool contains(const item_t *item, const void *data, size_t len) {
    if (!item || item->len < len) return false;
    for (size_t i = 0; i <= item->len - len; ++i)
        if (!memcmp(item->data + i, data, len)) return true;
    return false;
}

static void legacy_install(unsigned version, unsigned id) {
    reset(); saved(version, id); calibrate(id, version, 7);
    roi_def_t roi = zone(id);
    for (const char *kind = "dabks"; *kind; ++kind) {
        char key[16], old[16];
        assert(calibration_store_config_key(*kind, roi.id, version, key) == ESP_OK);
        item_t *p = find(2, key, false);
        if (!p) continue;
        snprintf(old, sizeof(old), "%c%08lx", *kind, (unsigned long)roi_crc32(roi.id, 36));
        assert((p->byte ? nvs_set_u8(2, old, p->data[0]) :
            nvs_set_blob(2, old, p->data, p->len)) == ESP_OK);
        assert(nvs_commit(2) == ESP_OK);
        assert(nvs_erase_key(2, key) == ESP_OK); assert(nvs_commit(2) == ESP_OK);
    }
    roi_blob_t config;
    assert(roi_store_snapshot(&config));
    put(1, ROI_NVS_KEY, &config, sizeof(config));
    assert(nvs_erase_key(1, "history") == ESP_OK); assert(nvs_commit(1) == ESP_OK);
}

int main(void) {
    /* Reinicios y cien reemplazos reales: no crecer por cada UUID de prueba. */
    reset();
    const char secret[] = "synthetic-wifi-and-identity";
    put(3, "wifi", secret, sizeof(secret)); put(4, "identity", secret, sizeof(secret));
    put(2, "future_format", secret, sizeof(secret));
    for (unsigned v = 1; v <= 100; ++v) {
        saved(v, v); calibrate(v, v, v);
        expect(v, v > 1 ? v - 1 : 0);
        assert(used() < 16000);
        assert(roi_store_init() == ESP_OK);
        expect(v, v > 1 ? v - 1 : 0);
        assert(contains(find(3, "wifi", false), secret, sizeof(secret)));
        assert(contains(find(4, "identity", false), secret, sizeof(secret)));
        assert(contains(find(2, "future_format", false), secret, sizeof(secret)));
    }
    unsigned before = writes; saved(100, 100);
    assert(writes == before); expect(100, 99); /* replay no gira el respaldo */
    roi_def_t stale = zone(101);
    assert(roi_store_save(&stale, 1, 100) == ESP_ERR_INVALID_STATE);
    assert(roi_store_save(&stale, 1, 98) == ESP_ERR_INVALID_STATE);
    expect(100, 99);

    /* Mismo UUID, geometria/version distinta: el kernel viejo no se pierde al
     * recalibrar la nueva configuracion (no basta guardar una lista de UUID). */
    reset(); saved(1, 1); calibrate(1, 1, 73);
    char key[16]; roi_def_t roi = zone(1);
    assert(calibration_store_config_key('k', roi.id, 1, key) == ESP_OK);
    item_t *kernel = find(2, key, false); assert(kernel);
    size_t old_len = kernel->len; void *old = malloc(old_len); assert(old);
    memcpy(old, kernel->data, old_len);
    saved(2, 1); calibrate(1, 2, 74);
    assert(contains(find(2, key, false), old, old_len)); free(old);
    expect(2, 1);
    assert(roi_store_init() == ESP_OK); expect(2, 1);

    /* Dos configuraciones, no dos zonas. Se conserva el conjunto completo. */
    reset();
    roi_def_t zones[3] = {zone(11), zone(12), zone(13)};
    for (unsigned i = 0; i < 3; ++i) zones[i].x = .33f * i;
    assert(roi_store_save(zones, 3, 1) == ESP_OK);
    for (unsigned i = 0; i < 3; ++i) zones[i].y = .4f;
    assert(roi_store_save(zones, 3, 2) == ESP_OK);
    roi_blob_t multi;
    assert(roi_store_snapshot(&multi) && multi.count == 3);
    assert(roi_store_previous_snapshot(&multi) && multi.count == 3);

    /* Ninguna generacion publicada se borra ante falta de espacio/commit fallido. */
    for (unsigned commit = 0; commit < 2; ++commit) {
        seeded();
        strcpy(commit ? fail_commit : fail_set, "history");
        roi = zone(3);
        assert(roi_store_save(&roi, 1, 3) != ESP_OK);
        expect(2, 1);
        fail_set[0] = fail_commit[0] = 0;
        assert(roi_store_init() == ESP_OK); expect(2, 1);
        saved(3, 3); expect(3, 2);
    }
    seeded(); capacity = used() - 1; roi = zone(3);
    assert(roi_store_save(&roi, 1, 3) == SPACE_ERROR);
    expect(2, 1); capacity = 24576;
    assert(roi_store_init() == ESP_OK); expect(2, 1);

    /* Si solo falla la relectura final, no recolectar nada: el commit pudo ser
     * durable. Un reinicio elige el manifiesto valido, no el cache RAM viejo. */
    seeded(); corrupt_after_write = true; roi = zone(3);
    assert(roi_store_save(&roi, 1, 3) == ESP_ERR_INVALID_CRC);
    corrupt_after_write = false; corrupt_read[0] = 0;
    roi_blob_t current;
    assert(roi_store_snapshot(&current) && current.config_version == 2);
    roi = zone(1);
    assert(calibration_store_config_key('k', roi.id, 1, key) == ESP_OK);
    assert(find(2, key, false)); /* anterior vieja intacta hasta verificar */
    assert(roi_store_init() == ESP_OK); expect(3, 2);
    assert(!find(2, key, false));

    /* Migracion de una instalacion llena de UUID retirados: conservar actual,
     * retirar huerfanos en lotes, no inventar un respaldo que no existia. */
    reset();
    roi_blob_t legacy = {0}; legacy.count = 1; legacy.config_version = 7;
    legacy.rois[0] = zone(7); roi_blob_seal(&legacy);
    put(1, ROI_NVS_KEY, &legacy, sizeof(legacy));
    for (unsigned i = 0; i < 100; ++i) {
        snprintf(key, sizeof(key), "k%08x", i);
        put(2, key, "orphan", 7);
    }
    assert(roi_store_init() == ESP_OK); expect(7, 0);
    assert(used() < 1000);
    calibrate(7, 7, 7); saved(8, 8); expect(8, 7);
    assert(!find(1, ROI_NVS_KEY, false));

    /* Migrar referencias legacy REALES, incluso con fallo a mitad: nunca
     * retirar la unica copia de la calibracion que ya funciona. */
    legacy_install(7, 7);
    roi = zone(7);
    char migrated[16], legacy_kernel[16];
    assert(calibration_store_config_key('k', roi.id, 7, migrated) == ESP_OK);
    snprintf(legacy_kernel, sizeof(legacy_kernel), "k%08lx",
             (unsigned long)roi_crc32(roi.id, 36));
    strcpy(fail_set, migrated);
    assert(roi_store_init() == ESP_OK); expect(7, 0);
    cal_store_pair_t pair;
    assert(calibration_store_get_active(roi.id, &pair) == ESP_OK);
    assert(pair.config_version == 7);
    cal_kernel_ref_t probe = {0};
    strcpy(probe.roi_id, roi.id); probe.config_version = probe.calibration_version = 7;
    assert(calibration_store_get_kernel_ref(&probe) == ESP_OK);
    assert(find(2, legacy_kernel, false));
    fail_set[0] = 0;
    assert(roi_store_init() == ESP_OK); expect(7, 0);
    assert(find(2, migrated, false) && !find(2, legacy_kernel, false));
    assert(calibration_store_get_active(roi.id, &pair) == ESP_OK);
    assert(calibration_store_get_kernel_ref(&probe) == ESP_OK);
    saved(8, 8); expect(8, 7);
    assert(find(2, migrated, false));
    saved(9, 9); expect(9, 8);
    assert(!find(2, migrated, false));

    /* Error de enumeracion: no convertirlo en permiso para borrar todo. */
    seeded(); fail_enum = true; roi = zone(3);
    assert(roi_store_save(&roi, 1, 3) == ESP_FAIL);
    fail_enum = false; expect(2, 1);
    seeded(); fail_erase = true;
    assert(roi_store_save(&roi, 1, 3) == ESP_FAIL);
    fail_erase = false; expect(2, 1);
    /* Una eliminacion no efectiva no debe producir un bucle infinito ni borrar
     * el respaldo: el mantenimiento se reintenta al reiniciar. */
    seeded(); erase_noop = true; saved(3, 3); expect(3, 2);
    erase_noop = false; assert(roi_store_init() == ESP_OK); expect(3, 2);

    /* El mismo guard cubre ROI y TODOS los escritores de calibracion. */
    seeded(); test_reentry = true;
    saved(3, 3); calibrate(3, 3, 3); test_reentry = false;
    expect(3, 2);

    /* Borrar todas las zonas tambien conserva la configuracion anterior. */
    assert(roi_store_save(NULL, 0, 4) == ESP_OK); expect(4, 3);
    /* El borrado manual explicito de TODA calibracion incluye archivos historicos. */
    cal_store_erase_report_t report;
    assert(calibration_store_erase_all(&report) == ESP_OK);
    assert(report.verified_empty);
    assert(roi_store_previous_snapshot(&legacy) && legacy.config_version == 3);
    assert(roi_store_snapshot(&legacy) && legacy.config_version == 4);
    saved(5, 5); expect(5, 4); /* se puede continuar tras mantenimiento */
    reset();
    puts("PASS: ROI retention, restart, 100 rotations, migration, same UUID, faults, writer guard");
    return 0;
}
