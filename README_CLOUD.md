# Registro de pruebas FOC en ThingSpeak

El firmware guarda una muestra cada 200 ms mientras el estado está en marcha. Al detenerse y quedar a menos de 5 rad/s, envía dos lotes HTTPS a ThingSpeak: tendencias de velocidad/corrientes RMS y variables Id/Iq. Esto evita llamadas de red en el lazo FOC. El buffer retiene hasta 900 muestras (aprox. 180 s); si una corrida dura más, conserva el inicio y omite muestras posteriores. Un reinicio durante la corrida pierde el buffer, porque se mantiene en RAM para no desgastar flash.

La nube muestra tendencias; no es un osciloscopio ni transmite las corrientes instantáneas a 2 kHz. Para revisar las senoidales y transitorios rápidos, conserva el CSV del monitor UART.

## 1. Crear los canales privados de registro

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

## 3. Preparar el control remoto

Para iniciar el perfil desde la página, crea un tercer canal privado y una app TalkBack en ThingSpeak. En el canal de estado configura:

1. `Estado` (0 reposo, 1 preparando, 2 prueba en curso, 3 subiendo, 4 terminada, 5 rechazada, 6 falla, 7 detenida)
2. `Tiempo transcurrido (s)`
3. `Tiempo restante (s)`
4. `Velocidad (rad/s)`
5. `Referencia (rad/s)`
6. `Código de falla`
7. `Subida pendiente`

En la app TalkBack copia su ID y API Key. Vuelve a ejecutar `provision_wifi.py` y acepta configurar el control remoto; ingresa el ID del canal de estado, su Write API Key, y los datos de TalkBack. El script genera un solo `wifi_nvs.bin` con el Wi-Fi, los dos canales de resultados y la configuración remota. Reescribe NVS por USB una vez con ese archivo.

El canal de estado debe ser diferente de los dos canales de registro. La página necesita el ID y la Read API Key de ese canal privado, además de las credenciales de lectura y TalkBack. Se introducen en el navegador y no se almacenan.

## 4. Iniciar y monitorear desde la página

El panel estático se publica en:

`https://angaa25.github.io/FOC_ESP32S3/`

Introduce los IDs/Read API Keys de los dos canales de registro, el ID/Read API Key del canal de estado y el ID/API Key de TalkBack. La página muestra si el ESP32 ha publicado estado recientemente. **Iniciar prueba** coloca un comando en TalkBack; el firmware lo acepta solo si tiene Wi-Fi, hora SNTP válida, está en reposo, sin falla ni actualización OTA y logra confirmar el estado en ThingSpeak. La cuenta regresiva empieza con esa confirmación, incluye la calibración/alineación y cubre el perfil de 30 segundos. **Paro remoto / reset** envía la orden al ESP32.

Al finalizar, el firmware carga los dos registros a ThingSpeak. La página espera que terminen las cargas y presenta automáticamente velocidad, corrientes RMS, Id e Iq en las cuatro gráficas. **Cargar último registro** sigue disponible para consultar manualmente.

El ESP32 debe quedar alimentado y conectado al Wi-Fi para recibir la orden; el botón de la web inicia el motor, no puede encender eléctricamente la placa.

Si GitHub Pages aún no está habilitado para el repositorio, en **Settings → Pages → Build and deployment** selecciona **GitHub Actions** y ejecuta el workflow `Deploy FOC cloud dashboard`.

## Límites de registro y tiempos de la nube

- Frecuencia de nube: 5 muestras/s; el flujo UART local mantiene su frecuencia propia.
- Buffer máximo: 900 muestras por corrida; sin tarjeta SD ni escritura flash durante la prueba.
- La subida inicia solo con el motor parado (reposo o falla) y Wi-Fi conectado.
- Si una corrida excede el buffer, las gráficas identifican la corrida, pero el registro queda truncado al final.
- Las llamadas bulk escriben muchos puntos en una solicitud; ThingSpeak limita cada solicitud gratuita a 960 puntos y requiere 15 s entre solicitudes sucesivas al mismo canal.
- En la licencia gratuita, ThingSpeak acepta una escritura por canal cada 15 s; el estado remoto se actualiza con ese límite y el panel descuenta el tiempo entre muestras.
