# Cambio de Wi-Fi sin volver a registrar la cámara

La contraseña del local se introduce una sola vez, en el portal de la Raspberry.
La cámara no necesita un alta nueva ni un borrado de NVS.

## Comportamiento

- Al arrancar/perder la conexión, intenta la red guardada: una ronda de hasta
  cinco intentos (el timeout total de espera de la ronda es 60 s).
- Si falla, pasa al AP de configuración de la RPI. Si no aparece, vuelve a
  buscarlo tras 15 s entre grupos de intentos, sin reiniciar las rondas de la
  red antigua. Se mantiene en recuperación hasta encontrarlo.
- Una vez en AP, consulta el estado TCP inmediatamente y cada 5 s.
- Cuando la RPI autoriza el cambio, pide sus credenciales guardadas, intenta
  conectar a la red final y las persiste solo después de obtener IP.
- Si la prueba falla, vuelve al AP. No borra identidad MQTT, ROI, calibración
  ni las credenciales persistidas anteriores.

La RPI actualizada abre AP + STA/TCP durante 10 minutos después de verificar y
guardar un cambio de SSID o contraseña. También se puede solicitar desde
**Actualizar Wi-Fi de dispositivos**, en el gateway de la app móvil. Se reutiliza
la contraseña local de la RPI; no viaja por el backend. No inicia descubrimiento.
Una primera instalación sigue necesitando **Agregar dispositivo** para el alta.

El AP debe ser compatible con las constantes de `main/modules/WIFI/wifi_lib.h`
y la dirección TCP de configuración. Con una sola radio, el AP y STA de la RPI
comparten canal de 2.4 GHz; el controlador debe soportar ese funcionamiento.
La entrega TCP conserva el protocolo actual, protegido por el Wi-Fi del AP,
sin TLS ni autenticación individual nueva del nodo.

## Activación y prueba física

1. Desplegar backend actualizado y recargar solo la app móvil. WEB queda
   congelada: no modificar, compilar ni desplegar hasta nuevo aviso del usuario.
2. En la RPI, desde `SelfIQ_RPI`, ejecutar `sudo bash update_registration.sh`.
3. Compilar este proyecto con ESP-IDF y flashear normalmente. **No ejecutar
   `erase-flash`**: se deben conservar identidad y configuración.
4. Con la cámara ya registrada, apagar la red anterior. Configurar la RPI en la
   nueva red una sola vez.
5. Verificar en la RPI `WIFI_UPDATE_OPEN`, y en la cámara
   `WIFI_RETRY_EXHAUSTED`, `LOCAL_AP_READY` y `STA_RECOVERED`.
6. Comprobar el heartbeat con el mismo UUID de nodo y conservar ROI/calibración.
7. Si la cámara se enciende después de vencer los 10 minutos, pulsar
   **Actualizar Wi-Fi de dispositivos**. No volver a registrar ni escribir la
   contraseña. Confirmar la reconexión mediante heartbeat, no solo la apertura.

Aforo y guía LED no están incluidos en este cambio de firmware.
