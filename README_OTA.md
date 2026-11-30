# FOC ESP32-S3: instalación inicial y OTA desde GitHub

Cada cinco minutos el firmware consulta la versión publicada mediante la API HTTPS de GitHub. Si es mayor que `OTA_FW_VERSION` en `main/ota_update.c`, descarga la imagen versionada `ota/releases/vN/FOC_ESP32S3.bin` por HTTPS. Solo instala con el motor en `ST_IDLE` y velocidad menor que 5 rad/s; mientras espera no acepta un nuevo arranque. Un fallo conserva el firmware anterior; el bootloader puede revertir una imagen nueva que no complete el arranque. La tabla OTA cabe en 4 MB; el registro de arranque de tu placa detectó 16 MB físicos.

OTA actualiza el firmware, no proporciona control remoto de Start/Stop ni de velocidad. No se instala mientras el motor esté en marcha.

## Primera instalación (una vez por USB)

El firmware que ya está en la placa usa una sola partición de aplicación, por lo que no puede recibir esta primera OTA. Para demostrar la descarga OTA, el repositorio conserva una imagen inicial `ota/FOC_ESP32S3_bootstrap_v1.bin` (versión 1) y publica `ota/FOC_ESP32S3.bin` como versión 3. La inicial se instala una sola vez por USB; después, al conectarse al Wi-Fi, la placa descargará las versiones nuevas cuando esté parada.

Abre la carpeta del proyecto en VS Code con la extensión ESP-IDF y, en su terminal ESP-IDF:

```powershell
idf.py set-target esp32s3
idf.py build
python -m esptool --chip esp32s3 --port COM15 --baud 460800 write-flash --flash-mode dio --flash-size 4MB --flash-freq 80m 0x0 build\bootloader\bootloader.bin 0x8000 build\partition_table\partition-table.bin 0xe000 build\ota_data_initial.bin 0x10000 ota\FOC_ESP32S3_bootstrap_v1.bin
```

Sustituye `COM15` por el puerto real. El comando instala tabla de particiones, bootloader y la imagen inicial v1. La tabla nueva requiere dos ranuras OTA; el flasheo por USB puede borrar la configuración NVS existente.

## Guardar las credenciales localmente

En la misma terminal ESP-IDF ejecuta:

```powershell
python .\provision_wifi.py
```

Escribe el SSID y la contraseña cuando se pidan. La contraseña no aparece mientras se teclea; el CSV temporal se elimina y `wifi_nvs.bin` queda ignorado por Git. No subas ese archivo ni lo compartas: contiene la clave de red.

Escribe el NVS generado en el ESP32 (ajusta el puerto):

```powershell
python -m esptool --chip esp32s3 --port COM15 write-flash 0x9000 wifi_nvs.bin
```

Después reinicia. Al llegar a reposo, el firmware confirma la imagen y conecta Wi-Fi. Revisa el monitor serial a 921600 baud para ver los mensajes `foc_ota`.

## Publicar una versión OTA posterior

1. Incrementa `OTA_FW_VERSION` en `main/ota_update.c` y cambia `ota/version.txt` al mismo número.
2. Compila con `idf.py build`.
3. Copia `build/FOC.bin` a `ota/FOC_ESP32S3.bin` y a una ruta nueva `ota/releases/vN/FOC_ESP32S3.bin` (N es la versión).
4. Sube los cambios al branch `main`. El ESP32 verificará la versión nueva y esperará a que el motor esté en reposo.

La primera instalación usa `ota/FOC_ESP32S3_bootstrap_v1.bin`; al provisionar Wi-Fi, la placa encuentra v3 en GitHub y ejecuta una actualización OTA estando en reposo.

## Seguridad y límites

- La clave Wi-Fi se lee desde NVS local (`net_cfg/ssid` y `net_cfg/pass`); no está en el código ni en este repositorio.
- La descarga usa HTTPS y el bundle de certificados de ESP-IDF. No desactives la validación TLS.
- El repositorio contiene el firmware compilado, pero no las credenciales ni el `sdkconfig` local.
- Para probar, mantén desconectada la carga mecánica y confirma primero la parada y el giro libre. Una actualización remota no equivale a una parada de emergencia.

## Registro de pruebas FOC en ThingSpeak

El firmware v3 registra tendencias en dos canales privados y sube los datos después de detener el motor. Consulta [README_CLOUD.md](README_CLOUD.md) para configurar ThingSpeak y usar el panel web. La interfaz se publica en `https://angaa25.github.io/FOC_ESP32S3/`.
