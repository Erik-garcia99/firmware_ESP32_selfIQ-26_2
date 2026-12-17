# Firmware ESP32-CAM — SelfIQ

Firmware del módulo de monitoreo de repisas del sistema **SelfIQ**.

Este repositorio contiene exclusivamente el firmware correspondiente a los módulos
basados en **ESP32-CAM + OV2640**.

El objetivo de este módulo es detectar cambios de ocupación en los espacios de una
repisa mediante procesamiento local de imágenes y comunicar los eventos detectados
hacia el gateway del sistema mediante MQTT.

> Este repositorio no contiene el firmware correspondiente a los módulos de aforo,
> monitoreo ambiental o guía mediante LEDs. Dichos módulos se mantienen de forma
> independiente.

---

## Descripción

El módulo ESP32-CAM forma parte de la capa IoT local del sistema SelfIQ.

Cada dispositivo se instala orientado hacia una repisa o zona de almacenamiento y
captura imágenes mediante la cámara OV2640.

El análisis habitual se realiza localmente en el microcontrolador y sus resultados
se publican como telemetría. También se pueden solicitar snapshots y capturas de
calibración, que se transfieren mediante el gateway; no es un servicio de video
continuo ni una conexión directa de la cámara con la nube.

El análisis se basa en regiones de interés o **ROI (Regions of Interest)** previamente
configuradas.

Sobre estas regiones se realizan operaciones simples sobre los píxeles para detectar
cambios relacionados con la ocupación del espacio observado.

Cuando se detecta un evento relevante, el dispositivo publica la información mediante
MQTT hacia el broker Mosquitto ejecutado en la Raspberry Pi Zero 2 W.

---

## Función dentro de la arquitectura

El ESP32-CAM no se comunica directamente con servicios de Internet.

El flujo correspondiente a este módulo es:

```text
        Repisa
           │
           ▼
      ┌───────────┐
      │  OV2640   │
      └─────┬─────┘
            │
            ▼
    ┌────────────────┐
    │    ESP32-CAM   │
    │                │
    │ Captura imagen │
    │ Procesa ROI    │
    │ Detecta cambio │
    └───────┬────────┘
            │
            │ MQTT
            ▼
    ┌────────────────┐
    │ Raspberry Pi   │
    │ Zero 2 W       │
    │                │
    │ Mosquitto      │
    │ SQLite         │
    │ Gateway Edge   │
    └───────┬────────┘
            │
            │ HTTPS / TLS
            ▼
        Backend Cloud
```

## Operación física

La ESP32-CAM se utiliza como **tarjeta integrada**: conectar el adaptador de
alimentación y encender. No se requiere cablear o medir por separado los GPIO
internos de la OV2640 para la prueba operativa.

- Utilizar alimentación de 5 V adecuada para la entrada correspondiente de la tarjeta; no aplicar 5 V al pin 3V3.
- Revisar polaridad, aislamiento y estabilidad de la alimentación.
- Fijar la cámara y mantener la orientación e iluminación usadas para configurar y calibrar la ROI.
- La cámara funciona con fuente externa; este módulo no mide nivel de batería.
- Una vez aprovisionada, la verificación normal se hace desde la Raspberry Pi y la app, sin USB ni monitor serial.

## Proyecto y actualización del firmware

El proyecto está en `firmware_ESP32/`, con entrada en `main/main.c`, destino
`esp32` y configuración ESP-IDF propia del repositorio.

Desde la raíz del repositorio:

```bash
cd firmware_ESP32
. "$IDF_PATH/export.sh"
idf.py build
```

Para actualizar mediante el adaptador de programación:

```bash
idf.py -p /dev/ttyUSB0 flash
```

Sustituir el puerto por el del adaptador. La puesta en modo de programación depende
del adaptador utilizado; no se necesitan conexiones de programación para la
operación normal con el firmware ya instalado. El monitor serial es opcional:

```bash
idf.py -p /dev/ttyUSB0 monitor
```

**No ejecutar `erase-flash` ni cambiar el target durante una actualización normal.**
Se conservan identidad, credenciales, ROI y referencias de calibración usando la
tabla de particiones compatible del proyecto. Si una actualización cambia las
particiones, revisar primero su procedimiento de migración: no asumir que cualquier
cambio de tabla preserva datos.

No editar `build/` ni `managed_components/`. No publicar credenciales, claves
privadas ni volcados de NVS.

## Arranque y comunicación con el gateway

1. Inicializa NVS, el almacenamiento de credenciales MQTT y el de calibración.
2. Recupera las ROI persistidas antes de iniciar MQTT y la tarea de cámara.
3. Inicia la tarea local de captura, independiente de la disponibilidad de Internet.
4. Recupera Wi-Fi o busca el AP de aprovisionamiento de la Raspberry Pi.
5. Obtiene credenciales MQTT por el protocolo TCP local cuando corresponde y descubre el broker por mDNS en la red normal.
6. Se registra como módulo `shelf_cam` y publica sus eventos hacia el gateway.

La Raspberry Pi gestiona el registro, los permisos MQTT y el enlace con el backend.
Si el almacenamiento de calibración no se puede preparar, el arranque se detiene
con un error; no se borra NVS automáticamente como recuperación.

## ROI, calibración y ocupación

Cada ROI identifica una zona de la imagen. El firmware conserva su configuración y
las referencias de calibración para procesar imágenes localmente.

- `roi_id` identifica la zona medida.
- `config_version` identifica la configuración asociada al resultado.
- `calibration_version` identifica la versión de calibración declarada.
- `roi_occ` informa ocupación visual porcentual; **no es cantidad de productos ni aforo de personas**.
- El arranque no crea automáticamente nuevas referencias de calibración.
- Si se cambia la orientación, la escena o la ROI, revisar la configuración y repetir la calibración mediante el flujo del sistema.

Los comandos de ROI y calibración deben enviarse desde el flujo de la app/backend,
con sus versiones y contexto. No reutilizar payloads incompletos ni referencias de
otra zona para dar por válida una medición.

## Verificación por MQTT y logs, sin USB

Desde una sesión SSH en la Raspberry Pi:

```bash
mosquitto_sub -h localhost -t 'selfiq/+/+/shelf_cam/#' -v
```

Para ver el servicio del gateway:

```bash
sudo journalctl -u selfiq.service -f -o short-iso
```

Para revisar el intervalo reciente:

```bash
sudo journalctl -u selfiq.service --since "10 minutes ago" -o short-iso --no-pager
```

Utilizar el acceso autorizado si el broker requiere autenticación, sin mostrar
credenciales en capturas. `localhost` se refiere al broker de la Raspberry Pi.

### Tópicos

Base: `selfiq/{branch_id}/{node_id}/shelf_cam`.

| Sufijo | Uso |
| --- | --- |
| `/status` | Estado publicado, por ejemplo `online` |
| `/telemetry` | Ocupación ROI y diagnósticos |
| `/ack` | Confirmación correlacionable con el `event_id` de telemetría |
| `/command` | Comando dirigido al nodo |
| `/command/ack` | Respuesta a comandos; correlacionar mediante `req_id` |

Un estado `online` retenido no basta para comprobar actividad reciente: verificar
eventos nuevos con identificadores y tiempos de operación crecientes.

### Datos observables

| Evento / campo | Interpretación |
| --- | --- |
| `roi_occ` | Ocupación visual de una ROI, en % |
| `cam_fps` | Tasa de captura reportada por el módulo; no FPS de video en vivo |
| `cam_heap` | Diagnóstico de memoria; no tamaño de JPEG |
| `cam_fails` | Diagnóstico de fallos reportado en la muestra |
| `cam_uptime` | Tiempo de operación reportado |
| `cam_profile` | Código numérico del perfil; usar también la respuesta textual de configuración |
| `uptime_ms` | Tiempo de operación del nodo al generar el evento |
| `captured_uptime_ms` | Tiempo de operación asociado a la captura analizada |

Estos tiempos no son fechas de calendario ni miden por sí solos la latencia hasta
el backend.

Ejemplo real de lectura:

```json
{"event_id":"esp-2805a52535c8-88f81c52c00c0454-00000006","event_type":"roi_occ","uptime_ms":55990,"data":{"roi_id":"99d62c31-765b-41a5-9924-d1c9d8e5652a","value":98,"config_version":105,"calibration_version":1,"captured_uptime_ms":55565}}
```

En esa sesión se observaron `cam_fps=0.216666669`, `cam_heap=57951`,
`cam_fails=0`, `cam_uptime=61` y `cam_profile=0`. Son valores de una captura
de prueba, no condiciones obligatorias para otras instalaciones. Un porcentaje
publicado no acredita exactitud sin comparación con una escena conocida.

## Configuración y snapshots

### Perfil de publicación

Ejemplo de comando observado:

```json
{"type":"cfg.set","req_id":"8969a705-76c7-465b-937f-abec3bf2ebb6","profile":"base","interval_s":5,"ttl_s":60}
```

Respuesta recibida en `/command/ack`:

```json
{"req_id":"8969a705-76c7-465b-937f-abec3bf2ebb6","type":"cfg_ack","ok":true,"profile":"base","interval_s":5,"ttl_s":60}
```

La coincidencia de `req_id` y `ok=true` confirma esa solicitud. El intervalo
configura la publicación; no debe confundirse con video continuo. El firmware
dispone de un perfil base de 5 s y recupera ese comportamiento cuando vence un
perfil no base. Para perfiles operativos, utilizar el control del sistema.

### Snapshot

```json
{"type":"snapshot.request","req_id":"f4d00c32-5033-42d4-bd4f-da5ee9dddf22"}
```

La solicitud se recibe por MQTT, pero **el JPEG no es el evento `roi_occ` ni el
ACK de telemetría**. El firmware dispone de un flujo de transferencia al gateway,
que gestiona el reenvío al backend.

Para comprobar una captura:

1. Solicitarla desde la app y registrar el identificador.
2. Correlacionar la solicitud con la recepción y el reenvío registrados en el gateway.
3. Verificar que la imagen mostrada sea nueva y corresponda a la escena.

Ver el comando en el broker acredita publicación, no recepción de la imagen.
Tampoco se deben atribuir el tamaño o la resolución de una captura anterior a una
nueva solicitud.

## Evidencia de conexión observada

En la prueba del 16/12/2026, el gateway registró la MAC `28:05:A5:25:35:C8`
como nodo `cb548402-d9c7-4e34-84fb-d6a8268ed2ac`.

| Hora del gateway | Resultado |
| --- | --- |
| 22:51:47–22:51:49 | Solicitud recibida, ACL MQTT ampliada y nodo registrado |
| 22:51:55–22:52:10 | Configuración `b6f1cd34-cfef-49a8-ac95-f6efbbe3dc15` sin ACK dentro de 15 s |
| 22:52:27–22:52:28 | Nueva solicitud y registro con la misma identidad |
| 22:52:44 | Nueva configuración `df06e04e-5ba4-4ed5-bf75-78c0fb651379` confirmada en 46 ms |

La repetición del registro no demuestra por sí sola reinicio o fallo de
alimentación. La respuesta posterior confirma una solicitud nueva, no convierte
el timeout anterior en éxito ni demuestra estabilidad continua.

## Pruebas y diagnóstico

| Comprobación | Criterio |
| --- | --- |
| Encendido y comunicación | Telemetría nueva del nodo correcto, no solo `online` |
| Registro | Identidad y permisos registrados por el gateway |
| Configuración | `cfg_ack ok=true` con el mismo `req_id` |
| Lectura ROI | Zona y versiones correctas; comparar antes/después de un cambio físico controlado |
| Imagen | Captura nueva recibida y escena reconocible |
| Persistencia | Consultar la base de datos y correlacionar nodo, `event_id`, ROI y valor |

Si faltan lecturas, revisar alimentación, registro, conectividad, ROI y calibración.
Si falta un ACK, conservar el `req_id` y revisar los logs antes de atribuir la causa.
Si cambia el montaje, revisar la validez de las referencias visuales.

Los mensajes `/ack` y `[INFLUX] … eventos resueltos (enviados o rechazados por
registro)` no prueban por sí solos persistencia en la nube. Verificar la serie
de esta cámara en la base de datos; las exportaciones del nodo de aforo no
acreditan almacenamiento de `roi_occ`.

Las pruebas operativas se documentan con MQTT, logs e imágenes. No se requiere
sondear GPIO internos del sensor, pero la seguridad y estabilidad de su
alimentación externa deben verificarse por separado.
