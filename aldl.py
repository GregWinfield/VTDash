"""GM / Holden 8192-baud ALDL: framing, a link that polls the ECU, and a
simulated car for testing without one.

A frame on the wire:

    [device id] [length] [mode] [data ...] [checksum]

    length   = 0x55 + the number of bytes between the length byte and the checksum
    checksum = whatever makes the whole frame sum to 0 (mod 256)

e.g. the VT V6 data-stream request "F5 57 01 00 B3" is ECU 0xF5, mode 1, message 0.

ALDL is one half-duplex wire shared by every module, so a USB cable hears its
own transmissions (an echo) as well as other modules' chatter.  Everything read
goes through one FrameParser, and the link sorts what it hears into echoes, the
reply it is waiting for, and other traffic.
"""
from __future__ import annotations

import collections
import math
import random
import re
import threading
import time
from dataclasses import dataclass

BAUD = 8192
LENGTH_BASE = 0x55
MAX_FRAME = 200      # longest frame accepted, in bytes on the wire
IDLE_GAP = 0.05      # bus quiet this long (s): a half-received frame will never finish

MODE_DATA = 0x01
MODE_SILENCE = 0x08
MODE_RESUME = 0x09


def parse_hex(text: str) -> bytes:
    """'F5 57 01 00', 'F5570100' or '0xF5,0x57' -> bytes."""
    cleaned = re.sub(r"0[xX]", "", text)
    cleaned = re.sub(r"[\s,;:]", "", cleaned)
    return bytes.fromhex(cleaned)


def checksum(body: bytes) -> int:
    return -sum(body) & 0xFF


def with_checksum(body: bytes) -> bytes:
    return bytes(body) + bytes([checksum(body)])


def wire_length(length_byte: int) -> int:
    """Whole-frame length on the wire, from its length byte."""
    return length_byte - LENGTH_BASE + 3


def is_frame(data: bytes) -> bool:
    return (len(data) >= 3 and data[1] >= LENGTH_BASE
            and wire_length(data[1]) == len(data) and sum(data) & 0xFF == 0)


def build_frame(device: int, mode: int, data: bytes = b"") -> bytes:
    payload = bytes([mode]) + bytes(data)
    return with_checksum(bytes([device, LENGTH_BASE + len(payload)]) + payload)


@dataclass
class Step:
    """One step of a connect or disconnect sequence."""
    kind: str                   # "send", "pause" or "listen"
    data: bytes = b""
    seconds: float = 0.0
    reply: dict | None = None   # ADX listen steps: body/start/size of the expected reply


class FrameParser:
    """Splits a byte stream into checksum-valid frames.

    Parsing is strictly in order: the bytes at the head of the buffer are a
    whole valid frame, an unfinished one (wait for more bytes), or junk (drop
    one byte and look again).  flush() is for when the bus has gone quiet:
    an unfinished head can then never complete, so it is junk too.
    """

    def __init__(self):
        self._buf = bytearray()
        self.junk_bytes = 0

    def feed(self, data: bytes) -> list[bytes]:
        self._buf.extend(data)
        return self._drain(final=False)

    def flush(self) -> list[bytes]:
        return self._drain(final=True)

    def _drop(self, n: int = 1) -> None:
        del self._buf[:n]
        self.junk_bytes += n

    def _drain(self, final: bool) -> list[bytes]:
        frames = []
        buf = self._buf
        while len(buf) >= 2:
            n = wire_length(buf[1])
            if buf[1] < LENGTH_BASE or n > MAX_FRAME:
                self._drop()
                continue
            if len(buf) < n:
                if not final:
                    break
                self._drop()
                continue
            if sum(buf[:n]) & 0xFF == 0:
                frames.append(bytes(buf[:n]))
                del buf[:n]
            else:
                self._drop()
        if final and buf:
            self._drop(len(buf))
        return frames


class ALDLLink:
    """Polls one ECU over an open serial port (or a SimulatedPort)."""

    ECHO_WINDOW = 1.0   # s: how long after sending a frame its echo may still turn up

    def __init__(self, port, definition):
        self.port = port
        self.defn = definition
        self.parser = FrameParser()
        self._echoes: collections.deque = collections.deque()   # (frame, time sent)
        self._backlog: collections.deque = collections.deque()  # frames read but not yet looked at
        self._last_rx = 0.0
        self.other = collections.Counter()    # device id -> frames heard from other modules
        self.other_since_connect = 0
        self.ok = self.timeouts = self.echoes = self.wrong_length = 0

    @property
    def junk_bytes(self) -> int:
        return self.parser.junk_bytes

    # -- reading ----------------------------------------------------------

    def _read_frames(self) -> list[bytes]:
        if self._backlog:
            frames = list(self._backlog)
            self._backlog.clear()
            return frames
        data = self.port.read(self.port.in_waiting or 1)
        now = time.monotonic()
        if data:
            self._last_rx = now
            return self.parser.feed(data)
        if now - self._last_rx >= IDLE_GAP:
            return self.parser.flush()
        return []

    def _is_echo(self, frame: bytes) -> bool:
        now = time.monotonic()
        while self._echoes and now - self._echoes[0][1] > self.ECHO_WINDOW:
            self._echoes.popleft()
        for i, (sent, _) in enumerate(self._echoes):
            if sent == frame:
                del self._echoes[i]
                self.echoes += 1
                return True
        return False

    def _listen(self, seconds: float, want=None) -> bytes | None:
        """Read for up to `seconds`; return the first frame `want` accepts, if given."""
        end = time.monotonic() + seconds
        while True:
            frames = self._read_frames()
            for i, frame in enumerate(frames):
                if self._is_echo(frame):
                    continue
                if want is not None and want(frame):
                    self._backlog.extend(frames[i + 1:])
                    return frame
                if frame[0] != self.defn.ecu_id:
                    self.other[frame[0]] += 1
                    self.other_since_connect += 1
            if time.monotonic() >= end:
                return None

    # -- writing ----------------------------------------------------------

    def _wait_quiet(self, limit: float = 0.3) -> None:
        """Let any frame already on the bus finish before talking over it."""
        end = time.monotonic() + limit
        while time.monotonic() < end and (
                self.port.in_waiting or time.monotonic() - self._last_rx < 0.01):
            self._listen(0)

    def send(self, frame: bytes) -> None:
        self._wait_quiet()
        self.port.write(frame)
        self._echoes.append((bytes(frame), time.monotonic()))

    # -- sequences --------------------------------------------------------

    def run(self, steps: list[Step]) -> None:
        target = None
        for st in steps:
            if st.kind == "send":
                self.send(st.data)
                target = st.data[0] if st.data else None
            elif st.kind == "pause":
                self._listen(st.seconds)
            elif st.kind == "listen":
                self._listen(st.seconds, lambda f, t=target: f[0] == t)

    def connect(self) -> None:
        """Quieten the bus (e.g. Mode 8 to the BCM) as the definition says."""
        self.run(self.defn.connect)
        self.other_since_connect = 0

    def disconnect(self) -> None:
        """Hand the bus back (Mode 9) so the car carries on as normal."""
        self.run(self.defn.disconnect)

    def poll(self) -> bytes | None:
        """Ask the ECU for one data-stream frame. None if no good reply came."""
        if self.defn.poll_prefix:
            self.run(self.defn.poll_prefix)
        req = self.defn.request
        self.send(req)
        frame = self._listen(self.defn.reply_timeout,
                             lambda f: f[0] == req[0] and f[2:3] == req[2:3] and f != req)
        if frame is None:
            self.timeouts += 1
            return None
        if self.defn.reply_length and len(frame) != self.defn.reply_length:
            self.wrong_length += 1
            return None
        self.ok += 1
        return frame


# ---------------------------------------------------------------------------
# Simulated car


class SimEngine:
    """A made-up one-minute drive cycle, warming up over the first two minutes,
    so the dash has believable numbers to show.  Values are keyed by slot."""

    def __init__(self):
        self.t0 = time.monotonic()
        self.rng = random.Random(1)
        self.running = True   # False: key on, engine off
        self.cranking = False  # True: the starter is turning the engine over

    def sample(self) -> dict[str, float]:
        t = time.monotonic() - self.t0
        c = t % 60.0
        n = self.rng.uniform
        if c < 10:
            thr, kmh = 0.0, 0.0                                   # idle
        elif c < 14:
            thr, kmh = 0.4 * math.sin(math.pi * (c - 10) / 4), 0.0  # blip the throttle
        elif c < 30:
            thr, kmh = 0.32, (c - 14) / 16 * 80                   # pull away
        elif c < 45:
            thr, kmh = 0.14, 80 + (c - 30) / 15 * 20              # cruise
        elif c < 52:
            thr, kmh = 0.0, 100 * (1 - (c - 45) / 7)              # coast down
        else:
            thr, kmh = 0.0, 0.0
        warm = min(1.0, t / 120)
        ect = 25 + 65 * warm + n(-0.3, 0.3)
        idle = 750 + 300 * (1 - warm)
        if kmh < 1:
            rpm = idle + thr * 4500
        else:
            gear = 1 + min(3, int(kmh // 28))
            rpm = max(idle, kmh * (95 / gear) * (1 + 0.15 * thr))
        rpm += n(-12, 12)
        maf = rpm / 1000 * (4.5 + 40 * thr)
        closed = ect > 45 and thr < 0.6 and not (kmh > 5 and thr == 0)
        phase = math.sin(2 * math.pi * 1.3 * t)
        if closed:
            o2_l = (780 if phase > 0 else 140) + n(-40, 40)
            o2_r = (760 if math.sin(2 * math.pi * 1.3 * t + 1.1) > 0 else 160) + n(-40, 40)
            stft = 3 * math.cos(2 * math.pi * 1.3 * t)
            afr = 14.7 + n(-0.2, 0.2)
        elif thr == 0:
            o2_l = o2_r = 60 + n(0, 30)
            stft, afr = 0.0, 19.5
        else:
            o2_l = o2_r = 860 + n(-20, 20)
            stft, afr = 0.0, 12.9
        knock = 2.8 if 15 < c < 16.5 else 0.0
        # Gear selector codes as the VT sends them: Park, through R and N into Drive to pull
        # away, then back through N and R to Park.  P 6, R 10, N 3, D 9.
        if c < 13.4 or c >= 57.6:
            gear = 6
        elif c < 13.7 or c >= 57.3:
            gear = 10
        elif c < 14.0 or c >= 57.0:
            gear = 3
        else:
            gear = 9
        spark = max(8.0, min(38.0, 15 + (rpm - idle) / 140 - thr * 12))
        out = {
            "rpm": rpm, "idle_target": idle, "vss": kmh, "ect": ect,
            "iat": 28 + (4 * warm if kmh < 1 else 0) + n(-0.3, 0.3),
            "batt": 14.1 + 0.05 * math.sin(t) + n(-0.03, 0.03),
            "tps": thr * 100, "maf": maf, "spark": spark, "knock": knock,
            "iac": (22 + 25 * (1 - warm) if kmh < 1 else 14) + n(-1, 1),
            "injpw": 1.9 + maf * 0.09, "afr": afr,
            "o2_l": o2_l, "o2_r": o2_r, "stft_l": stft, "stft_r": -stft * 0.8,
            "ltft_l": 3.9, "ltft_r": 2.3, "runtime": t, "prom_id": 0x1A5, "gear": gear,
        }
        if self.cranking or not self.running:
            out.update(rpm=0.0, vss=0.0, tps=0.0, maf=0.0, spark=0.0, knock=0.0, injpw=0.0,
                       batt=12.5, o2_l=450.0, o2_r=450.0, stft_l=0.0, stft_r=0.0)
        if self.cranking:
            out.update(rpm=220 + n(-15, 15), batt=10.2, maf=2.0, spark=10.0)
        return out


class SimulatedPort:
    """A stand-in for the serial port with a pretend car on the other end.

    It echoes what is written (like a real one-wire ALDL cable), chatters as a
    BCM until it is told Mode 8, and answers the definition's data request with
    a frame built from SimEngine through the definition's own byte map, at 8192
    baud timing.
    """

    BYTE_TIME = 10 / BAUD   # start + 8 data + stop bits
    name = "simulator"

    def __init__(self, definition, echo: bool = True, chatter_id: int = 0xF1):
        self.defn = definition
        self.echo = echo
        self.chatter_id = chatter_id
        self.timeout = 0.02
        self.is_open = True
        self.engine = SimEngine()
        self.answering = True   # False: the ECU ignores requests, as with the ignition off
        self.silenced = False
        self.silence_count = 0  # Mode 8 frames received, so tests can check when they're sent
        self._queue: collections.deque = collections.deque()   # (release time, byte)
        self._bus_free = time.monotonic()
        self._next_chatter = time.monotonic()
        self._lock = threading.Lock()

    def _schedule(self, data: bytes, earliest: float) -> None:
        t = max(earliest, self._bus_free)
        for b in data:
            t += self.BYTE_TIME
            self._queue.append((t, b))
        self._bus_free = t

    def _chatter(self, now: float) -> None:
        if self.silenced:
            self._next_chatter = now + 0.12
            return
        while self._next_chatter <= now:
            self._schedule(build_frame(self.chatter_id, 0x00, b"\x41\x10\x00"), self._next_chatter)
            self._next_chatter += 0.12

    @property
    def in_waiting(self) -> int:
        with self._lock:
            now = time.monotonic()
            self._chatter(now)
            count = 0
            for t, _ in self._queue:
                if t > now:
                    break
                count += 1
            return count

    def read(self, size: int = 1) -> bytes:
        deadline = time.monotonic() + (self.timeout or 0)
        out = bytearray()
        while True:
            with self._lock:
                now = time.monotonic()
                self._chatter(now)
                while self._queue and self._queue[0][0] <= now and len(out) < size:
                    out.append(self._queue.popleft()[1])
            if len(out) >= size or time.monotonic() >= deadline:
                return bytes(out)
            time.sleep(0.001)

    def write(self, data: bytes) -> int:
        with self._lock:
            now = time.monotonic()
            self._chatter(now)
            if self.echo:
                self._schedule(data, now)
            else:
                self._bus_free = max(now, self._bus_free) + len(data) * self.BYTE_TIME
            for frame in FrameParser().feed(data):
                self._react(frame)
        return len(data)

    def _react(self, frame: bytes) -> None:
        dev, mode = frame[0], (frame[2] if len(frame) > 3 else None)
        if dev == self.chatter_id and mode == MODE_SILENCE:
            self.silenced = True
            self.silence_count += 1
        elif dev == self.chatter_id and mode == MODE_RESUME:
            self.silenced = False
        elif dev == self.defn.ecu_id and frame == self.defn.request:
            if self.answering:
                self._schedule(self._reply(), self._bus_free + 0.004)
        elif dev == self.defn.ecu_id and mode in (MODE_SILENCE, MODE_RESUME):
            self._schedule(frame, self._bus_free + 0.002)   # the ECU acknowledges in kind

    def _reply(self) -> bytes:
        d = self.defn
        if d.data_start < 3:
            raise ValueError("the simulator needs data to start at byte 3 or later")
        need = max((p.offset + p.nbytes for p in d.params), default=0)
        size = d.packet_size or need
        if d.reply_length:
            size = max(size, d.reply_length - d.data_start - 1)
        packet = bytearray(size)
        state = self.engine.sample()
        for p in d.params:
            target = state.get(p.slot) if p.slot else None
            if target is None or p.offset + p.nbytes > size:
                continue
            raw = p.encode(target)
            if raw is not None:
                packet[p.offset:p.offset + p.nbytes] = p.to_bytes(raw)
        body = bytearray(d.data_start) + packet
        body[0], body[2] = d.ecu_id, d.request[2]
        body[1] = LENGTH_BASE + len(body) - 2
        return with_checksum(bytes(body))

    def reset_input_buffer(self) -> None:
        with self._lock:
            self._queue.clear()

    def flush(self) -> None:
        pass

    def close(self) -> None:
        self.is_open = False
