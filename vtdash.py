#!/usr/bin/env python3
"""VT Commodore V6 ALDL dash and logger.

    python vtdash.py                  live dash from the car (finds the FTDI cable itself)
    python vtdash.py --sim            the same dash fed by a simulated car, no cable needed
    python vtdash.py --sniff          listen to the bus for 10 s without transmitting
    python vtdash.py --probe          ask the ECU for 5 frames and print them
    python vtdash.py --redecode LOG   re-decode a log with another definition (--def)
    python vtdash.py --list-ports

The dash doesn't talk to the car until you tap Connect.  Start the engine first:
quietening the BCM while cranking can upset the immobiliser handshake.  If a
running engine stops, the dash hands the bus back by itself.  See README.md.
"""
from __future__ import annotations

import argparse
import collections
import csv
import json
import queue
import socket
import sys
import threading
import time
import traceback
import webbrowser
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

from aldl import BAUD, IDLE_GAP, ALDLLink, FrameParser, SimulatedPort
from definition import Definition, load_definition

HERE = Path(__file__).resolve().parent
DEFAULT_DEF = HERE / "definitions" / "vt_v6_a5_provisional.json"
LOG_DIR = HERE / "logs"
DASH_HTML = HERE / "web" / "dash.html"

# When to let go of the bus.  Cranking turns the engine at roughly 150-250 rpm.
ENGINE_RUNNING_RPM = 400   # below this the engine isn't running: stopping, stalled or being cranked
LOST_AFTER = 2             # missed replies, once the engine has run, that mean the ECU lost power (key off)
GIVE_UP_AFTER = 8          # missed replies before giving up when the engine hasn't run this connection
RESILENCE_GAP = 5.0        # s: other modules talking again this long after quietening them: quieten again


# ---------------------------------------------------------------------------
# Serial port


def list_serial_ports():
    from serial.tools import list_ports
    return sorted(list_ports.comports(), key=lambda p: p.device)


def find_cable() -> str | None:
    """The FTDI cable's port; failing that, the only USB serial port there is."""
    ports = list_serial_ports()
    ftdi = [p for p in ports if p.vid == 0x0403]
    if len(ftdi) > 1:
        raise RuntimeError("More than one FTDI cable (" + ", ".join(p.device for p in ftdi)
                           + "): pick one with --port")
    if ftdi:
        return ftdi[0].device
    usb = [p for p in ports if p.vid is not None]
    return usb[0].device if len(usb) == 1 else None


def open_serial(name: str):
    import serial
    return serial.Serial(name, BAUD, bytesize=8, parity="N", stopbits=1, timeout=0.02, write_timeout=1)


# ---------------------------------------------------------------------------
# CSV logs


def _num(v) -> str:
    if v is None:
        return ""
    s = f"{v:.4f}".rstrip("0").rstrip(".")
    return "0" if s in ("-0", "") else s


def log_header(defn: Definition) -> list[str]:
    return (["time_s", "clock"]
            + [f"{p.name} [{p.units}]" if p.units else p.name for p in defn.params]
            + [f.name for f in defn.flags] + ["marker", "frame_hex"])


def log_row(defn: Definition, t: float, clock: str, values: dict, flags: dict,
            marker: str, frame_hex: str) -> list:
    return ([f"{t:.3f}", clock] + [_num(values.get(p.key)) for p in defn.params]
            + ["" if flags.get(f.key) is None else int(flags[f.key]) for f in defn.flags]
            + [marker, frame_hex])


class CsvLog:
    def __init__(self, defn: Definition, folder: Path = LOG_DIR, prefix: str = "vt"):
        folder.mkdir(parents=True, exist_ok=True)
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        path, n = folder / f"{prefix}_{stamp}.csv", 2
        while path.exists():
            path, n = folder / f"{prefix}_{stamp}_{n}.csv", n + 1
        self.path = path
        self.defn = defn
        self.rows = 0
        self._f = open(path, "w", newline="", encoding="utf-8-sig")   # BOM so Excel reads °C right
        self._w = csv.writer(self._f)
        self._w.writerow(log_header(defn))
        self._flushed = time.monotonic()

    def write(self, s: dict, marker: str = "") -> None:
        self._w.writerow(log_row(self.defn, s["t"], s["clock"], s["values"], s["flags"], marker, s["frame"]))
        self.rows += 1
        if time.monotonic() - self._flushed > 1:
            self._f.flush()
            self._flushed = time.monotonic()

    def close(self) -> None:
        self._f.close()


# ---------------------------------------------------------------------------
# The running dash


class Hub:
    """Fans server-sent events out to every open dash page."""

    def __init__(self):
        self._clients: set[queue.Queue] = set()
        self._lock = threading.Lock()

    def subscribe(self) -> queue.Queue:
        q: queue.Queue = queue.Queue(maxsize=64)
        with self._lock:
            self._clients.add(q)
        return q

    def unsubscribe(self, q: queue.Queue) -> None:
        with self._lock:
            self._clients.discard(q)

    @staticmethod
    def encode(event: str, payload) -> bytes:
        return f"event: {event}\ndata: {json.dumps(payload, separators=(',', ':'))}\n\n".encode()

    def publish(self, event: str, payload) -> None:
        msg = self.encode(event, payload)
        with self._lock:
            for q in self._clients:
                try:
                    q.put_nowait(msg)
                except queue.Full:
                    pass   # a stalled page misses frames rather than stalling the logger


class App:
    def __init__(self, args, defn: Definition):
        self.args = args
        self.defn = defn
        self.hub = Hub()
        self.stopping = threading.Event()
        self.started = time.monotonic()
        self._lock = threading.Lock()
        self.log_prefix = "sim" if args.sim else "vt"
        self.log_on = not args.no_log           # log each connection to a new file
        self.log: CsvLog | None = None          # the open file, while connected
        self.marker_count = 0
        self._marker = ""
        self.state, self.detail, self.port_name = "starting", "", ""
        self.note = ""   # why the last connection ended; shown on the dash until the next Connect
        self.want_connect = threading.Event()   # set by Connect, cleared by Disconnect or a hand-back
        if getattr(args, "auto_connect", False):
            self.want_connect.set()
        self.link: ALDLLink | None = None
        self.latest: dict | None = None
        self._stamps: collections.deque = collections.deque(maxlen=20)
        self._rpm_key = next((p.key for p in defn.params if p.slot == "rpm"), None)

    # -- called from the dash ---------------------------------------------

    def meta(self) -> dict:
        d = self.defn
        return {
            "name": d.name, "source": d.source, "verified": d.verified, "badge": d.badge,
            "notes": d.notes, "warnings": d.warnings, "ecu_id": f"{d.ecu_id:02X}",
            "request": d.request.hex(" ").upper(),
            "params": [{"key": p.key, "name": p.name, "units": p.units, "lo": p.lo, "hi": p.hi,
                        "digits": p.digits, "slot": p.slot, "offset": p.offset, "bytes": p.nbytes,
                        "note": p.note, "labels": p.labels}
                       for p in d.params],
            "flags": [{"key": f.key, "name": f.name, "on": f.on, "off": f.off, "alarm": f.alarm}
                      for f in d.flags],
        }

    def status(self) -> dict:
        link = self.link
        hz = 0.0
        if len(self._stamps) > 1 and time.monotonic() - self._stamps[-1] < 2:
            hz = (len(self._stamps) - 1) / (self._stamps[-1] - self._stamps[0])
        return {
            "state": self.state, "detail": self.detail, "port": self.port_name, "sim": self.args.sim,
            "want": self.want_connect.is_set(), "note": self.note,
            "hz": round(hz, 1),
            "ok": link.ok if link else 0, "timeouts": link.timeouts if link else 0,
            "junk": link.junk_bytes if link else 0, "echo": bool(link and link.echoes),
            "other": {f"{k:02X}": v for k, v in link.other.items()} if link else {},
            "logging": self.log_on,
            "log_file": self.log.path.name if self.log else None,
            "log_rows": self.log.rows if self.log else 0,
            "markers": self.marker_count,
        }

    def publish_status(self) -> None:
        self.hub.publish("status", self.status())

    def request_connect(self, on: bool) -> None:
        """The dash's Connect / Disconnect button."""
        if on:
            self.note = ""
            self.want_connect.set()
        else:
            self.want_connect.clear()
        self.publish_status()

    def set_logging(self, on: bool) -> None:
        with self._lock:
            self.log_on = on   # a file opens at the next frame from the car
            if not on:
                self._close_log()
        self.publish_status()

    def _close_log(self) -> None:   # call with self._lock held
        if self.log is not None:
            self.log.close()
            print(f"Log saved: {self.log.path} ({self.log.rows} rows)")
            self.log = None

    def mark(self, text: str = "") -> dict:
        with self._lock:
            self.marker_count += 1
            label = (text or "").strip()[:60] or f"M{self.marker_count}"
            self._marker = f"{self._marker} | {label}" if self._marker else label
            return {"label": label, "logged": self.log is not None}

    # -- the polling loop -------------------------------------------------

    def set_state(self, state: str, detail: str = "") -> None:
        if (state, detail) != (self.state, self.detail):
            self.state, self.detail = state, detail
            print(f"[{datetime.now():%H:%M:%S}] {detail or state}")
            self.publish_status()

    def on_frame(self, frame: bytes) -> dict:
        now = time.monotonic()
        values, flags = self.defn.decode(frame)
        s = {"t": round(now - self.started, 3),
             "clock": datetime.now().strftime("%H:%M:%S.%f")[:-3],
             "values": {k: (None if v is None else round(v, 4)) for k, v in values.items()},
             "flags": flags, "frame": frame.hex(), "packet": self.defn.packet(frame).hex()}
        self._stamps.append(now)
        with self._lock:
            if self.log_on and self.log is None:
                self.log = CsvLog(self.defn, prefix=self.log_prefix)
                print(f"Logging to {self.log.path}")
            if self.log:
                self.log.write(s, self._marker)
            self._marker = ""
        self.latest = s
        self.hub.publish("sample", s)
        return values

    def _open_port(self):
        if self.args.sim:
            return SimulatedPort(self.defn, echo=not self.args.no_echo), "simulator"
        name = self.args.port or find_cable()
        if not name:
            return None, ""
        return open_serial(name), name

    def poller(self) -> None:
        """Talks to the car only between Connect and a hand-back; otherwise transmits nothing."""
        while not self.stopping.is_set():
            if not self.want_connect.is_set():
                self._wait_for_connect()
                continue
            try:
                port, name = self._open_port()
            except Exception as e:   # port busy, unplugged mid-open, ...
                self._release("no-cable", f"Can't open the cable: {e}")
                continue
            if port is None:
                self._release("no-cable", "No ALDL cable found. Plug it in, or name it with --port COMx.")
                continue
            self.port_name = name
            self.link = link = ALDLLink(port, self.defn)
            try:
                self._session(link)
            except Exception as e:
                if not isinstance(e, OSError):
                    traceback.print_exc()
                self._release("cable-lost", f"Lost the cable on {name}: {e}")
            finally:
                try:
                    link.disconnect()   # Mode 9: let the BCM carry on as normal
                except Exception:
                    pass
                try:
                    port.close()
                except Exception:
                    pass
                with self._lock:
                    self._close_log()   # one log file per connection

    def _release(self, state: str, note: str) -> None:
        """Stop asking the car for data and wait for the next Connect."""
        self.want_connect.clear()
        self.note = note
        self.set_state(state, note)

    def _wait_for_connect(self) -> None:
        """Not connected: wait for Connect, checking for the cable every couple of seconds."""
        next_check = 0.0
        while not self.stopping.is_set() and not self.want_connect.is_set():
            if time.monotonic() >= next_check:
                next_check = time.monotonic() + 2
                self._show_idle()
            self.want_connect.wait(0.25)

    def _show_idle(self) -> None:
        if self.args.sim:
            return self.set_state("idle", "Simulated car ready. Tap Connect.")
        try:
            name = self.args.port or find_cable()
        except Exception as e:   # e.g. two FTDI cables
            return self.set_state("no-cable", str(e))
        if name:
            self.set_state("idle", f"Cable found on {name}. Start the engine, then tap Connect.")
        else:
            self.set_state("no-cable", "No ALDL cable found. Plug it in, or name it with --port COMx.")

    def _session(self, link: ALDLLink) -> None:
        where = "the simulated car" if self.args.sim else self.port_name
        ecu = self.defn.ecu_id
        self.set_state("connecting", f"Connecting to ECU {ecu:02X} on {where}")
        link.connect()
        misses = 0
        was_running = False
        last_connect = time.monotonic()
        # Quietening the BCM while the engine is being cranked can upset the immobiliser, and
        # a stopped engine may be restarted at once.  So Mode 8 goes out only at Connect and,
        # while the latest frame shows the engine running, when other modules start talking
        # again.  Anything that looks like the engine stopping, being cranked or losing power
        # (key off) hands the bus back instead.  Connecting with the engine off (0 rpm) is
        # allowed; the dash warns to disconnect before starting it.
        while not self.stopping.is_set() and self.want_connect.is_set():
            frame = link.poll()
            now = time.monotonic()
            if frame is None:
                misses += 1
                if was_running and misses >= LOST_AFTER:
                    return self._release("no-reply", "Lost the ECU (key turned off?), so the bus was handed "
                                                     "back to the car. Start the engine, then tap Connect.")
                if misses >= GIVE_UP_AFTER:
                    return self._release("no-reply", f"No answer from ECU {ecu:02X} on {where}, so the "
                                                     "dash stopped asking. Is the ignition on? Start the "
                                                     "engine, then tap Connect.")
                if misses >= 3:
                    self.set_state("no-reply", f"No answer from ECU {ecu:02X} on {where}. "
                                               "Is the ignition on and the engine running?")
                continue
            misses = 0
            values = self.on_frame(frame)
            rpm = values.get(self._rpm_key) if self._rpm_key else None
            running = rpm is not None and rpm >= ENGINE_RUNNING_RPM
            if running:
                was_running = True
            elif rpm is not None and (was_running or rpm > 0):
                return self._release("idle", "The engine stopped, so the bus was handed back to the car. "
                                             "Start it again, then tap Connect." if was_running else
                                             "The engine was being cranked, so the bus was handed back to "
                                             "the car. Tap Connect once it's running.")
            self.set_state("live", f"Live: ECU {ecu:02X} on {where}")
            # Other modules talking again: quieten them again, but only with the engine running.
            if running and link.other_since_connect >= 3 and now - last_connect > RESILENCE_GAP:
                link.connect()
                last_connect = time.monotonic()
        if not self.stopping.is_set():
            self._release("idle", "Disconnected: the bus is handed back to the car.")

    def status_loop(self) -> None:
        while not self.stopping.wait(1):
            self.publish_status()

    def shutdown(self) -> None:
        self.stopping.set()
        with self._lock:
            self._close_log()


def make_handler(app: App):
    class Handler(BaseHTTPRequestHandler):
        server_version = "VTDash"

        def log_message(self, *args):
            pass

        def _send(self, body: bytes, ctype: str, code: int = 200) -> None:
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def _json(self, obj, code: int = 200) -> None:
            self._send(json.dumps(obj).encode(), "application/json", code)

        def do_GET(self):
            path = self.path.split("?")[0]
            if path in ("/", "/index.html"):
                self._send(DASH_HTML.read_bytes(), "text/html; charset=utf-8")
            elif path == "/api/meta":
                self._json(app.meta())
            elif path == "/api/status":
                self._json(app.status())
            elif path == "/events":
                self._events()
            else:
                self._json({"error": "not found"}, 404)

        def do_POST(self):
            # Requiring a JSON content type stops other web pages posting here behind your back.
            if not (self.headers.get("Content-Type") or "").startswith("application/json"):
                return self._json({"error": "send JSON"}, 415)
            length = int(self.headers.get("Content-Length") or 0)
            try:
                body = json.loads(self.rfile.read(length) or b"{}")
            except ValueError:
                return self._json({"error": "bad JSON"}, 400)
            if self.path == "/api/connect":
                app.request_connect(bool(body.get("on")))
                self._json(app.status())
            elif self.path == "/api/log":
                app.set_logging(bool(body.get("on")))
                self._json(app.status())
            elif self.path == "/api/mark":
                self._json(app.mark(str(body.get("text") or "")))
            else:
                self._json({"error": "not found"}, 404)

        def _events(self):
            self.send_response(200)
            self.send_header("Content-Type", "text/event-stream")
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            q = app.hub.subscribe()
            try:
                self.wfile.write(Hub.encode("status", app.status()))
                if app.latest:
                    self.wfile.write(Hub.encode("sample", app.latest))
                self.wfile.flush()
                while not app.stopping.is_set():
                    try:
                        msg = q.get(timeout=10)
                    except queue.Empty:
                        msg = b": keep-alive\n\n"
                    self.wfile.write(msg)
                    self.wfile.flush()
            except OSError:
                pass   # page closed
            finally:
                app.hub.unsubscribe(q)

    return Handler


def run_dash(args, defn: Definition) -> None:
    app = App(args, defn)
    host = "0.0.0.0" if args.lan else "127.0.0.1"
    server = None
    for port in range(args.http_port, args.http_port + 10):
        try:
            server = ThreadingHTTPServer((host, port), make_handler(app))
            break
        except OSError:
            continue
    if server is None:
        sys.exit(f"No free port from {args.http_port} to {args.http_port + 9} for the dash.")
    url = f"http://127.0.0.1:{server.server_port}/"

    print(f"Definition: {defn.name} ({defn.source})")
    if not defn.verified:
        print(f"  !! {defn.badge or 'UNVERIFIED byte map'}: sanity-check the numbers against the car")
    for w in defn.warnings:
        print(f"  note: {w}")
    print(f"Dash: {url}")
    if args.lan:
        try:
            ips = [ip for ip in socket.gethostbyname_ex(socket.gethostname())[2] if not ip.startswith("127.")]
        except OSError:
            ips = []
        for ip in ips:
            print(f"      http://{ip}:{server.server_port}/  (from a phone on the same network)")
    print(f"Log:  {'a new file in ' + str(LOG_DIR) + ' each time you connect' if app.log_on else 'off'}")
    if app.want_connect.is_set():
        print("Connecting straight away (--auto-connect): the engine should already be running.")
    else:
        print("Start the engine, then tap Connect on the dash.")
    print("Ctrl+C to stop.\n")

    threading.Thread(target=app.poller, name="poller", daemon=True).start()
    threading.Thread(target=app.status_loop, name="status", daemon=True).start()
    if not args.no_browser:
        webbrowser.open(url)
    try:
        server.serve_forever(poll_interval=0.25)
    except KeyboardInterrupt:
        print("\nStopping: handing the bus back to the car...")
    finally:
        app.stopping.set()
        for t in threading.enumerate():
            if t.name == "poller":
                t.join(timeout=3)
        app.shutdown()
        server.server_close()


# ---------------------------------------------------------------------------
# One-off tools


def _cable_name(args) -> str:
    name = args.port or find_cable()
    if not name:
        sys.exit("No ALDL cable found. Plug it in, or name it with --port COMx (see --list-ports).")
    return name


def sniff(args) -> None:
    """Print every frame on the bus. Transmits nothing, so it's safe any time."""
    name = _cable_name(args)
    port = open_serial(name)
    parser = FrameParser()
    by_id: dict[int, collections.Counter] = collections.defaultdict(collections.Counter)
    print(f"Listening on {name} for {args.seconds:g} s, transmitting nothing...\n")
    t0 = last = time.monotonic()
    try:
        while time.monotonic() - t0 < args.seconds:
            data = port.read(port.in_waiting or 1)
            now = time.monotonic()
            if data:
                last = now
                frames = parser.feed(data)
            else:
                frames = parser.flush() if now - last >= IDLE_GAP else []
            for f in frames:
                by_id[f[0]][(len(f), f[2] if len(f) > 3 else None)] += 1
                line = f.hex(" ").upper()
                print(f"{now - t0:7.3f}s  {line if len(line) < 110 else line[:107] + '...'}")
    except KeyboardInterrupt:
        pass
    finally:
        port.close()
    print("\nSummary (device id: frames by length/mode):")
    if not by_id:
        print("  nothing heard. Ignition on? Cable in the diagnostic plug under the dash?")
    for dev, kinds in sorted(by_id.items()):
        detail = ", ".join(f"{n}x len {ln}" + (f" mode {m:02X}" if m is not None else "")
                           for (ln, m), n in kinds.most_common())
        print(f"  {dev:02X}: {detail}")
    print(f"  unframed bytes: {parser.junk_bytes}")


def probe(args, defn: Definition) -> None:
    """Quieten the bus, ask for 5 frames, print them raw and decoded, hand the bus back."""
    name = _cable_name(args) if not args.sim else "simulator"
    port = SimulatedPort(defn) if args.sim else open_serial(name)
    link = ALDLLink(port, defn)
    print(f"Probing ECU {defn.ecu_id:02X} on {name}: request {defn.request.hex(' ').upper()}\n")
    try:
        link.connect()
        for i in range(5):
            frame = link.poll()
            if frame is None:
                print(f"{i + 1}: no reply")
                continue
            print(f"{i + 1}: {len(frame)} bytes  {frame.hex(' ').upper()}")
            values, _ = defn.decode(frame)
            shown = [p for p in defn.params if p.slot in ("rpm", "ect", "batt", "vss", "tps", "iac", "spark")]
            print("   " + ",  ".join(f"{p.name} {_num(values.get(p.key))} {p.units}".rstrip() for p in shown))
    finally:
        link.disconnect()
        port.close()
    print(f"\nreplies {link.ok}, no reply {link.timeouts}, wrong length {link.wrong_length}, "
          f"echoes {link.echoes} (cable echo {'yes' if link.echoes else 'no'}), unframed bytes {link.junk_bytes}")
    if link.other:
        print("other modules heard: " + ", ".join(f"{k:02X} x{v}" for k, v in link.other.items()))


def redecode(args, defn: Definition) -> None:
    src = Path(args.redecode)
    out = src.with_name(src.stem + "_redecoded.csv")
    with open(src, newline="", encoding="utf-8-sig") as f_in, \
            open(out, "w", newline="", encoding="utf-8-sig") as f_out:
        rows = csv.reader(f_in)
        header = next(rows)
        try:
            i_frame = header.index("frame_hex")
        except ValueError:
            sys.exit(f"{src.name} has no frame_hex column, so it can't be re-decoded")
        i_marker = header.index("marker") if "marker" in header else None
        w = csv.writer(f_out)
        w.writerow(log_header(defn))
        n = 0
        for row in rows:
            if len(row) <= i_frame or not row[i_frame]:
                continue
            values, flags = defn.decode(bytes.fromhex(row[i_frame]))
            marker = row[i_marker] if i_marker is not None else ""
            w.writerow(log_row(defn, float(row[0]), row[1], values, flags, marker, row[i_frame]))
            n += 1
    print(f"Re-decoded {n} rows with {defn.name}: {out}")


def main() -> None:
    try:
        sys.stdout.reconfigure(errors="replace", line_buffering=True)
    except AttributeError:
        pass
    ap = argparse.ArgumentParser(description="VT Commodore V6 ALDL dash and logger.")
    ap.add_argument("--port", help="COM port of the ALDL cable (default: find the FTDI cable)")
    ap.add_argument("--def", dest="defn", default=str(DEFAULT_DEF),
                    help="data-stream definition: this tool's .json or a TunerPro .adx")
    ap.add_argument("--sim", action="store_true", help="use a simulated car instead of the cable")
    ap.add_argument("--no-echo", action="store_true", help=argparse.SUPPRESS)
    ap.add_argument("--auto-connect", action="store_true",
                    help="connect at start-up instead of waiting for the Connect button "
                         "(only when the engine is already running)")
    ap.add_argument("--no-log", action="store_true", help="don't write a CSV log")
    ap.add_argument("--no-browser", action="store_true", help="don't open the dash in a browser")
    ap.add_argument("--lan", action="store_true",
                    help="also serve the dash to other devices on the network, e.g. a phone on the laptop's hotspot")
    ap.add_argument("--http-port", type=int, default=8192, help="dash web port (default 8192)")
    ap.add_argument("--sniff", action="store_true", help="print bus traffic without transmitting")
    ap.add_argument("--seconds", type=float, default=10, help="how long --sniff listens (default 10)")
    ap.add_argument("--probe", action="store_true", help="ask the ECU for 5 frames and print them")
    ap.add_argument("--redecode", metavar="LOG", help="re-decode a log's raw frames with --def")
    ap.add_argument("--list-ports", action="store_true", help="list serial ports")
    args = ap.parse_args()

    if args.list_ports:
        ports = list_serial_ports()
        for p in ports:
            vid = f"{p.vid:04X}:{p.pid:04X}" if p.vid is not None else "built-in"
            print(f"{p.device:8} {vid:10} {p.description}" + ("   <- FTDI" if p.vid == 0x0403 else ""))
        if not ports:
            print("No serial ports.")
        return
    if args.sniff:
        return sniff(args)
    try:
        defn = load_definition(args.defn)
    except (OSError, ValueError) as e:
        sys.exit(f"Can't load definition {args.defn}: {e}")
    if args.redecode:
        return redecode(args, defn)
    if args.probe:
        return probe(args, defn)
    run_dash(args, defn)


if __name__ == "__main__":
    main()
