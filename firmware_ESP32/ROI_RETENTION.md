# Retención automática: configuración vigente y anterior

Solo ESP32-CAM. No requiere cambios de app, backend, Raspberry, aforo, guía ni
WEB. La limpieza ocurre en la cámara, también sin conexión a la nube.

## Política

- Se conserva **el conjunto de zonas vigente y el inmediatamente anterior**,
  no un máximo de dos zonas físicas.
- Las referencias de calibración (`d/a/b/s/k`) se identifican por UUID de zona
  **y versión de configuración**. Cambiar geometría y recalibrar el mismo UUID
  no sobrescribe las referencias de la configuración anterior.
- `selfiq_roi/history` contiene ambos conjuntos y un CRC. Solo después de
  escribir, confirmar y releer ese manifiesto se publica el nuevo conjunto en
  RAM y se recolectan las referencias que no pertenecen a ninguno de los dos.
- Un replay idéntico no rota el respaldo ni reescribe el manifiesto. Una versión
  antigua, o una geometría distinta con la misma versión, se rechaza.
- No se restaura automáticamente una configuración/calibración antigua ni se
  habilitan mediciones con referencias de otra versión. El respaldo es local;
  este cambio no añade un botón de restauración.
- Recalibrar sin cambiar la versión de configuración sigue usando los bancos
  de calibración existentes; no crea otra configuración histórica.

## Actualización desde firmware anterior

Al arrancar, se admite el blob legacy `selfiq_roi/set`. Las referencias
huérfanas de zonas retiradas se recolectan protegiendo las referencias vigentes.
Las claves por UUID del formato anterior se copian a sus claves por versión,
se confirman y se releen **antes** de retirar las originales. Si no hay espacio
o falla una copia, las originales siguen disponibles y se reintenta después.

El firmware anterior no guardaba la geometría previa: no se puede reconstruir
ese respaldo desde UUID huérfanos. Se empieza a conservar la anterior al aplicar
el primer conjunto nuevo con este firmware.

La clave legacy de geometría se retira únicamente tras publicar y verificar el
manifiesto nuevo. **No bajar después a un firmware antiguo sin un plan de
respaldo/migración**: no entiende las claves por versión ni el manifiesto.

## Fallos y límites

- Todos los escritores de ROI/calibración comparten una guardia: no se permite
  una rotación o limpieza concurrente con captura persistida, commit o borrado.
- Si falla la escritura/commit del manifiesto, no se recolectan referencias
  protegidas. Si solo falla su relectura, el resultado durable es incierto:
  tampoco se recolecta; un reinicio carga el manifiesto válido de NVS.
- Una eliminación fallida no se considera completada: se comprueba ausencia.
  Se reintenta al arrancar, al recibir el mismo conjunto o antes del siguiente.
- `ROI_RETAINED` identifica las versiones conservadas; `ROI_PRUNED` informa
  claves retiradas; `ROI_PRUNE_PENDING` indica mantenimiento pendiente.
- No se modifica la tabla de particiones. Dos configuraciones también tienen
  que caber físicamente en NVS: no se garantiza capacidad para cualquier número
  o tamaño de referencias. Ante falta de espacio se informa error, **nunca**
  se ejecuta un borrado total como recuperación automática.
- Solo se recolectan claves reconocidas de `selfiq_cal`. Wi-Fi, identidad,
  broker y otros namespaces no se modifican. El slot experimental de pruebas
  `selfiq_vexp/reference` no se borra automáticamente.
- El mantenimiento manual `wipe_calibration` sigue siendo destructivo y
  explícito: elimina todas las calibraciones, incluidas las de respaldo, pero
  no las geometrías. No es parte de la operación normal.

## Verificación y prueba física

```bash
python3 -m unittest discover -s test -p 'test_roi_retention.py' -v
bash test/run_host_tests.sh managed_components/espressif__cjson/cJSON
. "$IDF_PATH/export.sh"
idf.py build
python test/check_calibration_stack.py build/firmware_ESP32.elf
```

Las pruebas host compilan los almacenes reales con ASan/UBSan y NVS simulada:
100 rotaciones con calibración/kernel y reinicios, misma UUID en dos versiones,
limpieza heredada en lotes, migración de referencias vigentes, fallos de
migración/espacio/commit/relectura/eliminación/enumeración, replay, versiones
antiguas, exclusión de escritores y conservación de Wi-Fi/identidad.
La simulación de capacidad no reproduce la fragmentación ni los cortes físicos
de flash; esos casos requieren la placa.

Flashear normalmente **sin `erase-flash`** y sin cambiar particiones. Comprobar
en placa más de diez cambios de configuración con calibración, reinicios y los
logs `ROI_RETAINED`/`ROI_PRUNED`, junto con las estadísticas NVS. Confirmar que
la zona vigente sigue midiendo y conserva identidad/Wi-Fi. La prueba física y
los cortes de alimentación reales quedan pendientes.
