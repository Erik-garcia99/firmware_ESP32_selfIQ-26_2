# Almacenamiento de calibración de ESP32-CAM

## Motivo

La NVS principal de 24 KiB puede conservar identidad, Wi-Fi y ROI, pero no ofrece
espacio suficiente para todos los kernels y sus actualizaciones copy-on-write.
Un kernel de unos 5.3 KiB puede guardarse en vacío y fallar al escribir el lleno.
El resultado es `ESP_ERR_NVS_NOT_ENOUGH_SPACE` y ausencia de `roi_occ`, aunque
el JPEG se haya subido correctamente.

## Distribución (flash de 4 MiB)

| Partición | Offset | Tamaño | Uso |
|---|---:|---:|---|
| `nvs` | `0x9000` | 24 KiB | Wi-Fi, identidad, ROI y respaldo legacy |
| `phy_init` | `0xf000` | 4 KiB | PHY |
| `factory` | `0x10000` | 1500 KiB | App; offset y tamaño conservados |
| `nvs_mqtt` | `0x200000` | 64 KiB | Credenciales MQTT; sin cambios |
| `nvs_cal` | `0x210000` | 512 KiB | Namespace `selfiq_cal`, kernels, borradores, bancos y selectores |

Las particiones existentes no se mueven ni se amplían sobre otras regiones.
512 KiB deja margen para kernels de hasta 1024 tiles (16 bytes por tile), las
generaciones vigente/anterior de ROI, descriptores y escrituras copy-on-write.
El límite de producción sigue siendo el definido por el motor; no se aumenta.

## Migración

Antes de cargar ROI o iniciar cámara/MQTT, el firmware inicializa `nvs_cal`.
Nunca formatea automáticamente una partición ni vuelve a la NVS pequeña ante
un error.

En el primer arranque copia todas las claves blob/u8 de `nvs/selfiq_cal`, hace
commit y verifica cada copia byte a byte. Solo al finalizar publica el marcador
`nvs_cal/cal_migration/complete=1`. Una copia parcial se reintenta tras reiniciar;
un tipo desconocido o un error de lectura/escritura/verificación impide publicar
la migración e iniciar la operación del nodo.

El namespace original se conserva intacto como respaldo. No es un espejo: tras
la migración todas las lecturas, escrituras, poda y borrado de calibración usan
`nvs_cal`. El marcador vive fuera de `selfiq_cal`, para que un borrado explícito
de calibraciones no resucite datos antiguos en el siguiente arranque.
Los metadatos ROI siguen en la NVS principal. La configuración experimental
`selfiq_vexp` no se mueve.

**Rollback:** un firmware anterior no entiende `nvs_cal` y verá solo el respaldo
antiguo. No volver a él suponiendo que contiene las calibraciones nuevas.
Conservar un respaldo de flash antes del primer despliegue.

## Despliegue

Desde `firmware_ESP32`, con ESP-IDF 6.0.2 activado:

```bash
idf.py build
idf.py -p /dev/ttyUSB0 flash monitor
```

Usar el puerto real de la placa. Se necesita `flash` completo para actualizar
también la tabla de particiones; **no basta `app-flash`**. No ejecutar
`erase-flash`. El flasheo normal no borra las particiones de datos; si la región
nueva no está vacía o está corrupta, el firmware se detiene con diagnóstico,
sin formatearla. No forzar un borrado sin respaldo y diagnóstico.

No se flashea automáticamente una imagen de datos sobre `nvs_cal`; se inicializa
y migra en el primer arranque. No se requieren cambios de RPi/backend/app ni
credenciales nuevas para esta actualización.

## Validación en placa

1. El arranque muestra `nvs_cal` de 512 KiB y
   `SELFIQ_CAL_NVS: nvs_cal lista: usadas=... libres=... disponibles=...`.
2. Se mantienen identidad, Wi-Fi, conexión TLS y ROI/versiones.
3. Las calibraciones legacy completas siguen legibles tras migrar.
4. Una calibración previamente incompleta debe repetirse con una sesión nueva:
   copiar una referencia incompleta no reconstruye los datos que nunca se guardaron.
5. Capturar vacío y lleno; verificar kernel guardado, lleno persistido y ACK
   `stored` en ambas capturas. Confirmar; no debe aceptarse un kernel ausente,
   de otra versión o con `full_pixels=0`.
6. Verificar `roi_occ`, lectura en app y persistencia después de reiniciar.
7. Repetir con varias ROI/generaciones y registrar estadísticas de capacidad.
8. Ante fallos de persistencia no debe emitirse éxito: se envía un ACK `failed`
   con identidad completa y `persisted=false`, sin subir una imagen de la
   captura cuyo kernel falló.

El watchdog no se desactiva ni se amplía. Los reinicios `TG1WDT_SYS_RESET` y
los avisos `FB-OVF`/`FB-SIZE` requieren reproducción y diagnóstico en hardware;
esta actualización no acredita su resolución.

## Pruebas host

```bash
bash test/run_host_tests.sh managed_components/espressif__cjson/cJSON
python3 -m unittest discover -s test -p 'test_calibration_storage.py' -v
python3 -m unittest discover -s test -p 'test_roi_retention.py' -v
```

La migración se prueba con el código real y NVS simulada: copia de blob/selector,
aislamiento, reinicio, copia parcial, fallos de commit (incluido marcador),
lectura/verificación, partición ausente/llena, tipo desconocido y borrado sin
resurrección de backup. La geometría de particiones también se comprueba.
Las pruebas de retención/almacén siguen usando una partición lógica simulada;
no sustituyen la prueba física ni miden el comportamiento temporal del driver.
