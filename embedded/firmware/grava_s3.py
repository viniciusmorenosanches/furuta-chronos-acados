# Flashing without BOOT/RESET (extra_scripts of platformio.ini). Before the upload:
#   - board in flashing mode (USB-Serial-JTAG, 303A:1001): flash it;
#   - firmware running (port "furuta", 303A:4001): send "btp -bootloader" through TraceKit's btp_term.py (the board
#     hands the USB back to the USB-Serial-JTAG and restarts in the ROM flashing mode for 30 s) and wait up to 20 s
#     for the ROM port to show up (Windows takes longer than PlatformIO waits).
# esptool exits with watchdog_reset (board_upload.after_reset), which clears the flashing request and runs the app.
import os
import subprocess
import sys
import time

Import("env")  # noqa: F821  (SCons)

ESPRESSIF = 0x303A
PID_JTAG, PID_APP = 0x1001, 0x4001
BTP_TERM = os.path.join(env.subst("$PROJECT_DIR"), "components", "TraceKit", "tools", "btp_term.py")  # noqa: F821


def _porta(pid):
    from serial.tools import list_ports
    achadas = [p for p in list_ports.comports() if p.vid == ESPRESSIF and p.pid == pid]
    if not achadas:
        return None
    # USB-Serial-JTAG has two interfaces with a COM port: the serial one is .0 (MI_00)
    achadas.sort(key=lambda p: (not (p.location or "").endswith(".0"), p.device))
    return achadas[0].device


def _antes_do_upload(source, target, env):
    jtag = _porta(PID_JTAG)
    if not jtag:
        app = _porta(PID_APP)
        if not app:
            print("grava_s3: no board (neither 'furuta' nor USB-JTAG). Hold BOOT, press RESET, release BOOT.")
            env.Exit(1)
        print("grava_s3: btp -bootloader on %s (close TraceView if the port is busy)" % app)
        r = subprocess.run([sys.executable, BTP_TERM, app, "btp -bootloader", "--wait", "0.5"],
                           env=dict(os.environ, PYTHONIOENCODING="utf-8"))
        if r.returncode != 0:
            print("grava_s3: %s did not answer btp -bootloader (is TraceView holding the port?)" % app)
            env.Exit(1)
        t0 = time.time()
        while not jtag and time.time() - t0 < 20:
            time.sleep(0.3)
            jtag = _porta(PID_JTAG)
        if not jtag:
            print("grava_s3: the ROM port did not show up in 20 s. Hold BOOT, press RESET, release BOOT.")
            env.Exit(1)
        time.sleep(1.0)   # let the Windows driver finish bringing the port up
    print("grava_s3: flashing on %s" % jtag)
    env.Replace(UPLOAD_PORT=jtag)


env.AddPreAction("upload", _antes_do_upload)  # noqa: F821
env.AddPreAction("uploadfs", _antes_do_upload)  # noqa: F821  (data/ -> LittleFS: furuta.key, wifi.txt)
