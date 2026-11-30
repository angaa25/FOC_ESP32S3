# Registro de pruebas FOC en ThingSpeak

El firmware guarda una muestra cada 200 ms mientras el estado está en marcha. Al detenerse y quedar a menos de 5 rad/s, envía dos lotes HTTPS a ThingSpeak: tendencias de velocidad/corrientes RMS y variables Id/Iq. Esto evita llamadas de red en el lazo FOC. El buffer retiene hasta 900 muestras (aprox. 180 s); si una corrida dura más, conserva el inicio y omite muestras posteriores. Un reinicio durante la corrida pierde el buffer, porque se mantiene en RAM para no desgastar flash.

La nube muestra tendencias; no es un osciloscopio ni transmite las corrientes instantáneas a 2 kHz. Para revisar las senoidales y transitorios rápidos, conserva el CSV del monitor UART.

## 1. Crear dos canales privados

En ThingSpeak crea dos canales y deja ambos privados. Anota el ID del canal y su **Write API Key**. No subas estas claves al repositorio ni las pegues en un issue.

Canal 1 — Velocidad y fases:

1. `Velocidad (rad/s)`
2. `Referencia velocidad (rad/s)`
3. `IA RMS (A)`
4. `IB RMS (A)`
5. `IC RMS (A)`
6. `Vbus (V)`
7. `Temperatura (°C)`
8. `Código de falla`

Canal 2 — Ejes FOC:

1. `Id (A)`
2. `Referencia Id (A)`
3. `Iq (A)`
4. `Referencia Iq (A)`
5. `Solicitud Iq (A)`
6. `Modulación (pu)`
7. `Estado motor`
8. `Estado referencia`

La página web necesita los dos IDs y, como son privados, sus **Read API Keys**. Las claves de lectura se introducen en la página desde el navegador y no se guardan en ella.

## 2. Guardar Wi-Fi y claves de escritura localmente

En la terminal ESP-IDF del proyecto:

```powershell
python .\provision_wifi.py
```

Ingresa el SSID/contraseña y los dos IDs de canal; las contraseñas y Write API Keys se solicitan ocultas. El script genera `wifi_nvs.bin`, que queda ignorado por Git. No lo compartas: contiene secretos. Debes reescribir la configuración completa si cambias el Wi-Fi o los canales.

Con el motor/potencia desconectados, escribe la partición NVS por USB (sustituye `COM15` por el puerto detectado):

```powershell
python -m esptool --chip esp32s3 --port COM15 write-flash 0x9000 wifi_nvs.bin
```

Esto reemplaza el contenido previo de NVS, así que el binario debe incluir las credenciales actuales de Wi-Fi además de las claves ThingSpeak.

## 3. Abrir el panel de historial

El panel estático se publica en:

`https://angaa25.github.io/FOC_ESP32S3/`

Introduce ambos ID y Read API Keys, y pulsa **Cargar prueba**. El panel encuentra el último identificador de corrida compartido por ambos canales y presenta velocidad, corrientes RMS, Id e Iq en cuatro gráficas. Puede tardar unos segundos después de detener el motor mientras se completa la subida.

Si GitHub Pages aún no está habilitado para el repositorio, en **Settings → Pages → Build and deployment** selecciona **GitHub Actions** y ejecuta el workflow `Deploy FOC cloud dashboard`.

## Límites de registro

- Frecuencia de nube: 5 muestras/s; el flujo UART local mantiene su frecuencia propia.
- Buffer máximo: 900 muestras por corrida; sin tarjeta SD ni escritura flash durante la prueba.
- La subida inicia solo con el motor parado (reposo o falla) y Wi-Fi conectado.
- Si una corrida excede el buffer, las gráficas identifican la corrida, pero el registro queda truncado al final.
- Las llamadas bulk escriben muchos puntos en una solicitud; ThingSpeak limita cada solicitud gratuita a 960 puntos y requiere 15 s entre solicitudes sucesivas al mismo canal.
