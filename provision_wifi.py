"""Generate a local-only NVS image with Wi-Fi credentials for the ESP32-S3."""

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

    try:
        with tempfile.TemporaryDirectory(prefix="foc_nvs_") as tmp:
            csv_path = Path(tmp) / "credentials.csv"
            with csv_path.open("w", newline="", encoding="utf-8") as file:
                writer = csv.writer(file, lineterminator="\n")
                writer.writerow(("key", "type", "encoding", "value"))
                writer.writerow(("net_cfg", "namespace", "", ""))
                writer.writerow(("ssid", "data", "string", ssid))
                writer.writerow(("pass", "data", "string", password))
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
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
