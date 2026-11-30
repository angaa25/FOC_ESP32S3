"""Generate a local-only NVS image with Wi-Fi and optional ThingSpeak credentials."""

import csv
import getpass
import os
from pathlib import Path
import subprocess
import sys
import tempfile


PROJECT = Path(__file__).resolve().parent
IDF_PATH = Path(os.environ.get("IDF_PATH", r"C:\esp\v6.0\esp-idf"))
GENERATOR = IDF_PATH / "components" / "nvs_flash" / "nvs_partition_generator" / "nvs_partition_gen.py"
OUTPUT = PROJECT / "wifi_nvs.bin"


def main() -> int:
    if not GENERATOR.is_file():
        print(f"No encuentro el generador NVS de ESP-IDF: {GENERATOR}", file=sys.stderr)
        print("Abre la terminal ESP-IDF o define IDF_PATH y vuelve a ejecutar.", file=sys.stderr)
        return 1

    ssid = input("SSID Wi-Fi: ").strip()
    password = getpass.getpass("Contraseña Wi-Fi (no se muestra): ")
    if not ssid or len(ssid.encode("utf-8")) > 32 or len(password.encode("utf-8")) > 64:
        print("SSID o contraseña fuera del tamaño admitido por Wi-Fi.", file=sys.stderr)
        return 1

    channel_a_text = input("ID del canal ThingSpeak para velocidad/corrientes RMS (vacío para omitir nube): ").strip()
    channel_b_text = input("ID del canal ThingSpeak para Id/Iq (vacío para omitir nube): ").strip()
    if bool(channel_a_text) != bool(channel_b_text):
        print("Ingresa ambos ID de canal o deja ambos vacíos.", file=sys.stderr)
        return 1
    cloud_config = None
    if channel_a_text:
        try:
            channel_a = int(channel_a_text, 10)
            channel_b = int(channel_b_text, 10)
        except ValueError:
            print("Los ID de canal deben ser números enteros.", file=sys.stderr)
            return 1
        if channel_a <= 0 or channel_b <= 0 or channel_a == channel_b or max(channel_a, channel_b) > 0xFFFFFFFF:
            print("Usa dos ID de canal positivos, distintos y de 32 bits.", file=sys.stderr)
            return 1
        key_a = getpass.getpass("Write API Key del canal de velocidad/corrientes (no se muestra): ").strip()
        key_b = getpass.getpass("Write API Key del canal Id/Iq (no se muestra): ").strip()
        valid_key = lambda key: 1 <= len(key) <= 32 and key.isascii() and key.isalnum()
        if not valid_key(key_a) or not valid_key(key_b):
            print("Las Write API Keys deben ser alfanuméricas y de máximo 32 caracteres.", file=sys.stderr)
            return 1
        cloud_config = (channel_a, channel_b, key_a, key_b)

    try:
        with tempfile.TemporaryDirectory(prefix="foc_nvs_") as tmp:
            csv_path = Path(tmp) / "credentials.csv"
            with csv_path.open("w", newline="", encoding="utf-8") as file:
                writer = csv.writer(file, lineterminator="\n")
                writer.writerow(("key", "type", "encoding", "value"))
                writer.writerow(("net_cfg", "namespace", "", ""))
                writer.writerow(("ssid", "data", "string", ssid))
                writer.writerow(("pass", "data", "string", password))
                if cloud_config:
                    channel_a, channel_b, key_a, key_b = cloud_config
                    writer.writerow(("ts_cfg", "namespace", "", ""))
                    writer.writerow(("ch1", "data", "u32", channel_a))
                    writer.writerow(("ch2", "data", "u32", channel_b))
                    writer.writerow(("key1", "data", "string", key_a))
                    writer.writerow(("key2", "data", "string", key_b))
            subprocess.run(
                [sys.executable, str(GENERATOR), "generate", str(csv_path), str(OUTPUT), "0x5000"],
                check=True,
            )
    except (OSError, subprocess.CalledProcessError) as exc:
        print(f"No se pudo generar wifi_nvs.bin: {exc}", file=sys.stderr)
        return 1
    finally:
        password = ""

    print(f"Generado {OUTPUT} (archivo local ignorado por Git).")
    print("Flashea el firmware y luego escribe este NVS en la dirección 0x9000.")
    print("Ejemplo: python -m esptool --chip esp32s3 --port COM15 write-flash 0x9000 wifi_nvs.bin")
    if cloud_config:
        print("Se guardaron localmente los dos canales y sus Write API Keys; no compartas wifi_nvs.bin.")
    else:
        print("Nube omitida: el firmware solo usará las credenciales Wi-Fi.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
