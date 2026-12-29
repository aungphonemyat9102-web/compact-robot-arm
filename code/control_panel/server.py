#!/usr/bin/env python3
"""
New Robot Arm Control Panel (5 motors) - USB bridge

Connects to the Arduino over USB and serves the control panel at
http://localhost:8765. Uses only Python's built-in modules.

Other computers on the same Wi-Fi can open it too, but must type the PIN in
pin.txt first. This Mac doesn't need the PIN. To change the PIN, edit pin.txt
(at least 6 characters) and restart.

Run:  python3 server.py
Stop: Ctrl+C
Close the Arduino IDE's Serial Monitor first - only one program can use the port.
"""
import glob
import hmac
import ipaddress
import json
import os
import secrets
import select
import subprocess
import termios
import threading
import time
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs

HTTP_PORT = int(os.environ.get("PORT", "8765"))
HERE = os.path.dirname(os.path.abspath(__file__))

log = deque(maxlen=300)   # (id, text)
log_lock = threading.Lock()
next_id = 1
serial_fd = None
serial_name = None
serial_bt = False     # True when the link is Bluetooth (arm can't answer)
bt_linked = False     # the Mac can open the port without a real link, so check
bt_id = secrets.randbelow(62)
BT_IDS = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789"
write_lock = threading.Lock()

# ---------- PIN for other computers ----------
PIN_FILE = os.path.join(HERE, "pin.txt")
MAX_WRONG = 5          # wrong PINs allowed before a pause
LOCK_SECONDS = 60
sessions = set()       # browsers that typed the right PIN (forgotten on restart)
auth_lock = threading.Lock()
wrong_count = 0
locked_until = 0.0

LOGIN_PAGE = """<!DOCTYPE html><html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Robot Arm Control Panel</title><style>
body{font:16px/1.5 system-ui,sans-serif;background:#f6f5f1;color:#1f1e1c;margin:0}
form{max-width:320px;margin:15vh auto 0;padding:24px;background:#fff;
border:1px solid #e2e0d8;border-radius:12px}h1{font-size:20px;margin:0 0 12px}
input,button{font:inherit;width:100%;box-sizing:border-box;padding:10px;
margin-top:10px;border-radius:8px;border:1px solid #8b8a84}
button{background:#14745a;color:#fff;border:0;cursor:pointer}p{color:#b03a08;margin:10px 0 0}
</style></head><body><form method="post" action="/login"><h1>Robot arm control panel</h1>
<label for="pin">Type the PIN</label>
<input id="pin" name="pin" type="password" inputmode="numeric" autocomplete="off" autofocus>
<button>Open</button>MESSAGE</form></body></html>"""


def load_pin():
    if not os.path.exists(PIN_FILE):
        fd = os.open(PIN_FILE, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
        with os.fdopen(fd, "w") as f:
            f.write(f"{secrets.randbelow(10**6):06d}\n")
    with open(PIN_FILE) as f:
        pin = f.read().strip()
    if len(pin) < 6:
        raise SystemExit("pin.txt must have at least 6 characters")
    return pin


def try_pin(given):
    """Return (session token or None, message)."""
    global wrong_count, locked_until
    with auth_lock:
        if time.monotonic() < locked_until:
            return None, "Too many wrong tries. Wait a minute, then try again."
        if hmac.compare_digest(given.encode(), PIN.encode()):
            wrong_count = 0
            token = secrets.token_urlsafe(32)
            sessions.add(token)
            return token, ""
        wrong_count += 1
        if wrong_count >= MAX_WRONG:
            wrong_count = 0
            locked_until = time.monotonic() + LOCK_SECONDS
        return None, "That PIN is not right."


def add_log(text):
    global next_id
    with log_lock:
        log.append((next_id, text))
        next_id += 1


def usb_ports():
    if os.environ.get("ARM_PORT"):          # for testing
        return [os.environ["ARM_PORT"]]
    return sorted(glob.glob("/dev/cu.usbserial*") + glob.glob("/dev/cu.usbmodem*"))


def bt_ports():
    return []                               # the new arm uses the USB cable only


def bt_link_up():
    """Ask macOS whether the module is really connected."""
    try:
        out = subprocess.run(["/usr/sbin/system_profiler", "SPBluetoothDataType"],
                             capture_output=True, text=True, timeout=10).stdout
    except (OSError, subprocess.SubprocessError):
        return False
    section = ""
    for text in map(str.strip, out.splitlines()):
        if text in ("Connected:", "Not Connected:"):
            section = text
        elif section == "Connected:" and text.endswith(":") and any(
                k in text.upper() for k in ("HC-0", "HC0", "DSD")):
            return True
    return False


def bt_frame(cmd):
    """~<id><command>*<crc>, sent twice; the Uno drops damage and repeats."""
    global bt_id
    bt_id = (bt_id + 1) % len(BT_IDS)
    body = (BT_IDS[bt_id] + cmd).encode("ascii", "replace")
    crc = 0xFFFF
    for b in body:
        crc ^= b
        for _ in range(8):
            crc = (crc >> 1) ^ 0xA001 if crc & 1 else crc >> 1
    return (b"~" + body + b"*%04X\n" % crc) * 2


def open_serial():
    """USB first (the arm can answer), Bluetooth if there is no USB cable."""
    ports = usb_ports() or bt_ports()
    if not ports:
        return None, None
    name = ports[0]
    fd = os.open(name, os.O_RDWR | os.O_NOCTTY)
    attrs = termios.tcgetattr(fd)
    attrs[0] = 0                                             # iflag
    attrs[1] = 0                                             # oflag
    attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL  # cflag
    attrs[3] = 0                                             # lflag (raw)
    attrs[4] = termios.B9600
    attrs[5] = termios.B9600
    attrs[6][termios.VMIN] = 1
    attrs[6][termios.VTIME] = 0
    termios.tcsetattr(fd, termios.TCSANOW, attrs)
    return fd, name


def reader():
    """Read lines from the Arduino; reconnect if unplugged."""
    global serial_fd, serial_name, serial_bt, bt_linked
    buf = b""
    last_check = last_up = 0.0
    while True:
        if serial_fd is None:
            try:
                serial_fd, serial_name = open_serial()
            except OSError as e:
                serial_fd = None
                add_log(f"[panel] could not open port: {e}")
            if serial_fd is None:
                time.sleep(2)
                continue
            serial_bt = serial_name in bt_ports()
            bt_linked = False
            last_check, last_up = 0.0, time.monotonic()
            if serial_bt:
                add_log("[panel] linking over Bluetooth...")
            else:
                add_log(f"[panel] connected to {serial_name}")
        try:
            if serial_bt:
                if usb_ports():
                    raise OSError("USB plugged in, switching to it")
                if not os.path.exists(serial_name):
                    raise OSError("Bluetooth port gone")
                if time.monotonic() - last_check > 5:
                    up = bt_link_up()
                    last_check = time.monotonic()
                    if up and not bt_linked:
                        add_log("[panel] Bluetooth linked")
                    bt_linked = up
                    if up:
                        last_up = last_check
                    elif last_check - last_up > 20:
                        raise OSError("Bluetooth not linked")
                if not select.select([serial_fd], [], [], 1)[0]:
                    continue
            data = os.read(serial_fd, 256)
            if not data:
                raise OSError("port closed")
        except OSError:
            add_log("[panel] Arduino disconnected - waiting for it...")
            try:
                os.close(serial_fd)
            except OSError:
                pass
            was_bt = serial_bt
            serial_fd = None
            serial_name = None
            serial_bt = bt_linked = False
            # macOS gets stuck if a Bluetooth port is reopened too quickly
            for _ in range(15 if was_bt else 1):
                time.sleep(1)
                if usb_ports():
                    break
            continue
        buf += data
        while b"\n" in buf:
            raw, buf = buf.split(b"\n", 1)
            text = raw.decode("utf-8", "replace").strip()
            if text:
                add_log(text)


def send(cmd):
    if serial_fd is None or (serial_bt and not bt_linked):
        return False
    with write_lock:
        try:
            cmd = cmd.strip()
            os.write(serial_fd, bt_frame(cmd) if serial_bt else (cmd + "\n").encode())
            return True
        except OSError:
            return False


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *args):
        pass  # keep the terminal quiet

    def _json(self, obj, code=200):
        body = json.dumps(obj).encode()
        self.send_response(code)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def _html(self, text, code=200):
        body = text.encode()
        self.send_response(code)
        self.send_header("Content-Type", "text/html; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def _allowed(self):
        """This Mac is always allowed; other computers need the PIN."""
        host = self.headers.get("Host", "").rsplit(":", 1)[0]
        if (ipaddress.ip_address(self.client_address[0]).is_loopback
                and host in ("localhost", "127.0.0.1")):
            return True
        for part in self.headers.get("Cookie", "").split(";"):
            name, _, value = part.strip().partition("=")
            if name == "arm_session":
                with auth_lock:
                    return value in sessions
        return False

    def _body(self, limit):
        try:
            length = int(self.headers.get("Content-Length", 0))
        except ValueError:
            length = 0
        return self.rfile.read(max(0, min(length, limit))).decode("utf-8", "replace")

    def do_GET(self):
        if not self._allowed():
            if self.path == "/":
                self._html(LOGIN_PAGE.replace("MESSAGE", ""))
            else:
                self._json({"error": "PIN needed"}, 401)
            return
        if self.path == "/" or self.path.startswith("/index.html"):
            with open(os.path.join(HERE, "index.html"), "rb") as f:
                body = f.read()
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
        elif self.path.startswith("/log"):
            since = 0
            if "since=" in self.path:
                try:
                    since = int(self.path.split("since=")[1].split("&")[0])
                except ValueError:
                    since = 0
            with log_lock:
                lines = [{"id": i, "text": t} for i, t in log if i > since]
            self._json({"connected": serial_fd is not None and (bt_linked or not serial_bt),
                        "port": serial_name, "bluetooth": serial_bt, "lines": lines})
        else:
            self._json({"error": "not found"}, 404)

    def do_POST(self):
        if self.path == "/login":
            given = parse_qs(self._body(200)).get("pin", [""])[0].strip()
            token, message = try_pin(given)
            if token is None:
                self._html(LOGIN_PAGE.replace("MESSAGE", f"<p>{message}</p>"), 401)
                return
            self.send_response(303)
            self.send_header("Location", "/")
            self.send_header("Set-Cookie",
                             f"arm_session={token}; HttpOnly; SameSite=Strict; Path=/")
            self.send_header("Content-Length", "0")
            self.end_headers()
            return
        if not self._allowed():
            self._json({"error": "PIN needed"}, 401)
            return
        if self.path == "/cmd":
            cmd = self._body(200)[:40]
            ok = send(cmd)
            if ok:
                add_log(f"> {cmd.strip()}")
            self._json({"ok": ok})
        else:
            self._json({"error": "not found"}, 404)


if __name__ == "__main__":
    PIN = load_pin()
    threading.Thread(target=reader, daemon=True).start()
    print(f"Robot Arm Control Panel: http://localhost:{HTTP_PORT}")
    ThreadingHTTPServer(("0.0.0.0", HTTP_PORT), Handler).serve_forever()
