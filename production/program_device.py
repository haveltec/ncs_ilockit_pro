#!/usr/bin/env python3
"""
Programmierskript fuer neue ILOCKIT-Platinen (nRF54L15).

Ablauf je Platine:
  1. Naechste Seriennummer aus der Seriennummern-Datei lesen
  2. Zufaelligen Farbcode (6 Ziffern 0..3) und App-ID (2 x 32 Bit) erzeugen
  3. Firmware mit nrfutil programmieren (Chip-Erase inkl. UICR)
  4. UICR beschreiben (Farbcode, Schloss-Version, Seriennummer, App-ID)
  5. Geraet auf dem Server anlegen
  6. Seriennummer hochzaehlen und Geraet in CSV protokollieren

Weitere Modi:
  --update          Firmware-Update per Programmiergeraet. Loescht nur die Bereiche, die die
                    Firmware belegt -> UICR (Seriennummer, Farbcode, App-ID) und Settings
                    (Bonds, Find-My-Provisionierung) bleiben erhalten. Kein Server-Aufruf.
  --restore SERIAL  Gesperrte/geloeschte Platine wiederherstellen: ggf. recover, komplett neu
                    programmieren und die UICR-Werte aus dem CSV-Protokoll erneut schreiben.
                    Kein Server-Aufruf, Seriennummern-Datei bleibt unveraendert.

Aufruf:
  python program_device.py              # Neue Platinen, Schleife: Platine fuer Platine
  python program_device.py --once       # nur eine Platine
  python program_device.py --update     # Firmware-Update (Schleife, mit --once nur eins)
  python program_device.py --restore 42 # Platine mit Seriennummer 42 wiederherstellen
  python program_device.py --config anderes.ini
"""

import argparse
import base64
import configparser
import csv
import datetime
import json
import re
import secrets
import subprocess
import sys
import urllib.error
import urllib.request
from pathlib import Path

SCRIPT_DIR = Path(__file__).resolve().parent

UICR_COLORCODE = 0x00FFD500
UICR_LOCK_VERSION = 0x00FFD504
UICR_SERIAL = 0x00FFD508
UICR_APP_ID_A = 0x00FFD510
UICR_APP_ID_B = 0x00FFD514


class StepError(Exception):
    pass


def resolve(path_str):
    p = Path(path_str)
    return p if p.is_absolute() else (SCRIPT_DIR / p).resolve()


def load_config(path):
    if not path.exists():
        sys.exit(f"Konfiguration {path} nicht gefunden. Bitte config.example.ini nach config.ini kopieren und anpassen.")
    cfg = configparser.ConfigParser(inline_comment_prefixes=(";",))
    cfg.read(path, encoding="utf-8")
    return cfg


# --------------------------------------------------------------------------- Seriennummer

def read_serial(serial_file):
    if not serial_file.exists():
        raise StepError(f"Seriennummern-Datei {serial_file} nicht gefunden")
    text = serial_file.read_text(encoding="utf-8").strip()
    try:
        serial = int(text, 0)
    except ValueError:
        raise StepError(f"Ungueltige Seriennummer in {serial_file}: '{text}'")
    if not 0 < serial <= 99999:
        raise StepError(f"Seriennummer {serial} ausserhalb 1..99999")
    return serial


def write_serial(serial_file, serial):
    serial_file.write_text(f"{serial}\n", encoding="utf-8")


# --------------------------------------------------------------------------- Werte erzeugen

def generate_colorcode():
    """6 Ziffern 0..3 (Farbindizes), dezimal kodiert wie von ili_read_uicr() erwartet.
    Aktuell fest 000000 (frueher zufaellig: secrets.randbelow(4) je Ziffer)."""
    digits = [0] * 6
    return int("".join(map(str, digits))), "".join(map(str, digits))


def generate_app_id():
    a = secrets.randbits(32)
    b = secrets.randbits(32)
    return a, b


def name_prefix_from_lock_version(lock_version):
    product = chr(lock_version & 0xFF)
    variant = chr((lock_version >> 8) & 0xFF)
    subvariant = chr((lock_version >> 16) & 0xFF)
    hw = (lock_version >> 24) & 0xFF
    return f"{product}{variant}{subvariant}{hw:02d}"


# --------------------------------------------------------------------------- nrfutil

def nrfutil(args, debugger_serial):
    cmd = ["nrfutil", "device", *args]
    if debugger_serial:
        cmd += ["--serial-number", debugger_serial]
    print("  > " + " ".join(cmd))
    result = subprocess.run(cmd, capture_output=True, text=True)
    if result.returncode != 0:
        raise StepError(f"nrfutil fehlgeschlagen ({result.returncode}):\n{result.stdout}\n{result.stderr}")
    return result.stdout


def program_firmware(firmware, debugger_serial, erase_mode="ERASE_ALL", reset="RESET_NONE"):
    if not firmware.exists():
        raise StepError(f"Firmware-Datei {firmware} nicht gefunden")
    nrfutil(["program", "--firmware", str(firmware),
             "--options", f"chip_erase_mode={erase_mode},reset={reset},verify=VERIFY_READ"], debugger_serial)


def is_protected(debugger_serial):
    """True = Access-Port gesperrt (All/Secure), False = offen, None = Status nicht erkennbar."""
    out = nrfutil(["protection-get"], debugger_serial)
    print("  " + out.strip().replace("\n", "\n  "))
    words = set(re.findall(r"[a-z]+", out.lower()))
    if words & {"all", "secure"}:
        return True
    if "none" in words:
        return False
    return None


def recover(debugger_serial):
    nrfutil(["recover"], debugger_serial)


def write_uicr(values, debugger_serial):
    for address, value in values:
        nrfutil(["write", "--address", f"0x{address:08X}", "--value", f"0x{value:08X}"], debugger_serial)


def reset_device(debugger_serial):
    nrfutil(["reset"], debugger_serial)


# --------------------------------------------------------------------------- Server

def auth_header(srv):
    token = srv.get("basic_token", "").strip()
    if not token:
        user = srv.get("user", "")
        password = srv.get("password", "")
        if not user:
            raise StepError("Keine Server-Zugangsdaten in der Konfiguration (user/password oder basic_token)")
        token = base64.b64encode(f"{user}:{password}".encode()).decode()
    return f"Basic {token}"


def create_on_server(srv, name, unique_id, app_id):
    url = srv.get("url").rstrip("/") + "/api/devices"
    body = {
        "name": name,
        "uniqueId": unique_id,
        "configured": srv.getint("configured", 3),
        "uartAvailable": srv.getboolean("uart_available", True),
        # Als JSON-Zahl oder -String; die Ziffern sind in beiden Faellen exakt (kein Rundungsverlust)
        "appId": int(app_id) if srv.getboolean("app_id_json_number", False) else app_id,
    }
    print(f"  > POST {url} {json.dumps(body)}")
    req = urllib.request.Request(
        url,
        data=json.dumps(body).encode(),
        method="POST",
        headers={"Content-Type": "application/json", "Authorization": auth_header(srv)},
    )
    try:
        with urllib.request.urlopen(req, timeout=20) as resp:
            print(f"  Server: HTTP {resp.status}")
    except urllib.error.HTTPError as e:
        raise StepError(f"Server-Fehler HTTP {e.code}: {e.read().decode(errors='replace')}")
    except urllib.error.URLError as e:
        raise StepError(f"Server nicht erreichbar: {e.reason}")


# --------------------------------------------------------------------------- Protokoll

def log_device(log_file, row):
    new = not log_file.exists()
    with log_file.open("a", newline="", encoding="utf-8") as f:
        w = csv.writer(f, delimiter=";")
        if new:
            w.writerow(LOG_COLUMNS)
        w.writerow(row)


LOG_COLUMNS = ["Zeit", "Seriennummer", "Name", "Farbcode", "appId_a", "appId_b", "appId", "Server", "lock_version"]


def find_logged_device(log_file, serial):
    """Letzten Protokolleintrag zur Seriennummer liefern (dict) oder StepError."""
    if not log_file.exists():
        raise StepError(f"Protokoll {log_file} nicht gefunden")
    match = None
    with log_file.open(newline="", encoding="utf-8") as f:
        for row in csv.DictReader(f, delimiter=";"):
            if row.get("Seriennummer", "").strip() == str(serial):
                match = row
    if match is None:
        raise StepError(f"Seriennummer {serial} nicht im Protokoll {log_file}")
    return match


# --------------------------------------------------------------------------- Ablauf

def program_one(cfg):
    fw = cfg["firmware"]
    dev = cfg["device"]
    srv = cfg["server"]

    debugger_serial = fw.get("debugger_serial", "").strip()
    serial_file = resolve(dev.get("serial_file", "serial.txt"))
    lock_version = int(dev.get("lock_version"), 0)
    prefix = dev.get("name_prefix", "").strip() or name_prefix_from_lock_version(lock_version)

    serial = read_serial(serial_file)
    colorcode, colorcode_str = generate_colorcode()
    app_id_a, app_id_b = generate_app_id()
    # v = 64-Bit-App-ID als vorzeichenlose Zahl (appId_b = obere, appId_a = untere 32 Bit),
    # z.B. 0xD9FCBD9601EA89AD -> 15707638052336339373
    app_id_value = (app_id_b << 32) | app_id_a
    app_id = srv.get("app_id_format", "{v}").format(a=app_id_a, b=app_id_b, v=app_id_value)

    unique_id = f"{prefix}-{serial:05d}"
    name = f"ILOCKIT-{unique_id}"

    print(f"\n=== {name} ===")
    print(f"  Farbcode: {colorcode_str}   appId_a: 0x{app_id_a:08X}   appId_b: 0x{app_id_b:08X}")

    print("[1/3] Firmware programmieren")
    program_firmware(resolve(fw.get("file")), debugger_serial)

    print("[2/3] UICR beschreiben")
    write_uicr([
        (UICR_COLORCODE, colorcode),
        (UICR_LOCK_VERSION, lock_version),
        (UICR_SERIAL, serial),
        (UICR_APP_ID_A, app_id_a),
        (UICR_APP_ID_B, app_id_b),
    ], debugger_serial)
    reset_device(debugger_serial)

    # Ab hier ist die Seriennummer auf der Platine verbraucht -> sofort hochzaehlen,
    # damit sie bei einem Server-Fehler nicht doppelt vergeben wird.
    write_serial(serial_file, serial + 1)

    server_state = "FEHLER"
    try:
        if srv.getboolean("skip", False):
            print("[3/3] Server-Anlage uebersprungen (skip = true)")
            server_state = "uebersprungen"
        else:
            print("[3/3] Geraet auf Server anlegen")
            create_on_server(srv, name, unique_id, app_id)
            server_state = "ok"
    finally:
        # Immer protokollieren, damit Farbcode/App-ID auch bei Server-Fehler nicht verloren gehen
        log_device(resolve(cfg["log"].get("file", "programmed_devices.csv")), [
            datetime.datetime.now().isoformat(timespec="seconds"), serial, name, colorcode_str,
            f"0x{app_id_a:08X}", f"0x{app_id_b:08X}", app_id, server_state, f"0x{lock_version:08X}",
        ])

    print(f"OK: {name} fertig.")


def update_one(cfg):
    """Firmware-Update ohne UICR/Settings zu loeschen."""
    fw = cfg["firmware"]
    debugger_serial = fw.get("debugger_serial", "").strip()

    print("\n=== Firmware-Update ===")
    print("[1/2] Schutzstatus pruefen")
    if is_protected(debugger_serial):
        raise StepError(
            "Access-Port ist gesperrt. Ein Update ohne Datenverlust ist nicht moeglich.\n"
            "Wiederherstellen mit: python program_device.py --restore <Seriennummer>\n"
            "(loescht alles, schreibt UICR-Werte aus dem Protokoll neu; Bonds und Find-My-Provisionierung gehen verloren)")

    print("[2/2] Firmware programmieren (nur belegte Bereiche loeschen)")
    update_file = resolve(fw.get("update_file", "").strip() or fw.get("file"))
    program_firmware(update_file, debugger_serial,
                     erase_mode="ERASE_RANGES_TOUCHED_BY_FIRMWARE", reset="RESET_SYSTEM")
    print("OK: Update fertig.")


def restore_one(cfg, serial):
    """Platine komplett neu programmieren und UICR mit den protokollierten Werten beschreiben."""
    fw = cfg["firmware"]
    dev = cfg["device"]
    debugger_serial = fw.get("debugger_serial", "").strip()

    entry = find_logged_device(resolve(cfg["log"].get("file", "programmed_devices.csv")), serial)
    colorcode = int(entry["Farbcode"])
    app_id_a = int(entry["appId_a"], 16)
    app_id_b = int(entry["appId_b"], 16)
    # Aeltere Protokolle ohne lock_version-Spalte -> Wert aus der Konfiguration
    lock_version = int(entry.get("lock_version") or dev.get("lock_version"), 0)

    print(f"\n=== Wiederherstellen {entry['Name']} ===")
    print(f"  Farbcode: {entry['Farbcode']}   appId_a: 0x{app_id_a:08X}   appId_b: 0x{app_id_b:08X}"
          f"   lock_version: 0x{lock_version:08X}")
    print("  ACHTUNG: Bonds und Find-My-Provisionierung werden geloescht und muessen neu eingerichtet werden.")
    if input("  Fortfahren? (j/n): ").strip().lower() != "j":
        raise StepError("Abgebrochen")

    print("[1/3] Schutzstatus pruefen")
    if is_protected(debugger_serial) is not False:
        print("  Gesperrt oder unbekannt -> recover")
        recover(debugger_serial)

    print("[2/3] Firmware programmieren (Chip-Erase)")
    program_firmware(resolve(fw.get("file")), debugger_serial)

    print("[3/3] UICR beschreiben")
    write_uicr([
        (UICR_COLORCODE, colorcode),
        (UICR_LOCK_VERSION, lock_version),
        (UICR_SERIAL, serial),
        (UICR_APP_ID_A, app_id_a),
        (UICR_APP_ID_B, app_id_b),
    ], debugger_serial)
    reset_device(debugger_serial)
    print(f"OK: {entry['Name']} wiederhergestellt.")


def main():
    parser = argparse.ArgumentParser(description="ILOCKIT Platinen-Programmierung")
    parser.add_argument("--config", default=str(SCRIPT_DIR / "config.ini"))
    parser.add_argument("--once", action="store_true", help="nur eine Platine bearbeiten")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--update", action="store_true",
                      help="Firmware-Update ohne UICR und Settings zu loeschen")
    mode.add_argument("--restore", type=int, metavar="SERIAL",
                      help="Platine mit dieser Seriennummer aus dem Protokoll wiederherstellen")
    args = parser.parse_args()

    cfg = load_config(Path(args.config))

    if args.restore is not None:
        try:
            restore_one(cfg, args.restore)
        except StepError as e:
            sys.exit(f"\nFEHLER: {e}")
        return

    action = update_one if args.update else program_one

    while True:
        try:
            action(cfg)
        except StepError as e:
            print(f"\nFEHLER: {e}")
            if args.once:
                sys.exit(1)
        if args.once:
            break
        answer = input("\nNaechste Platine anschliessen und Enter druecken (q = Ende): ").strip().lower()
        if answer == "q":
            break


if __name__ == "__main__":
    main()
