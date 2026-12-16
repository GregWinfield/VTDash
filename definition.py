"""Data-stream definitions: which byte of the ECU's reply means what.

Two formats load:
  * JSON, this tool's own format (see definitions/vt_v6_a5_provisional.json)
  * TunerPro RT .adx files, the format the Holden community publishes its
    definitions in (e.g. the $A5 VT V6 ADX from pcmhacking.net)
"""
from __future__ import annotations

import ast
import json
import math
import re
import xml.etree.ElementTree as ET
from dataclasses import dataclass, field
from pathlib import Path

from aldl import MODE_RESUME, MODE_SILENCE, Step, build_frame, is_frame, parse_hex, with_checksum

# ---------------------------------------------------------------------------
# Equations such as "X * 0.75 + -40": parsed, checked, then run without builtins

_FUNCS = {"abs": abs, "min": min, "max": max, "round": round, "int": int,
          "sqrt": math.sqrt, "log": math.log, "log10": math.log10, "exp": math.exp}
_NODES = (ast.Expression, ast.BinOp, ast.UnaryOp, ast.Constant, ast.Name, ast.Load, ast.Call,
          ast.Add, ast.Sub, ast.Mult, ast.Div, ast.FloorDiv, ast.Mod, ast.Pow,
          ast.UAdd, ast.USub, ast.Invert,
          ast.BitAnd, ast.BitOr, ast.BitXor, ast.LShift, ast.RShift)


def compile_equation(text: str, names: set[str]):
    """Compile an equation into a function of {variable: value}.
    Only arithmetic, bit operations, the named variables and a few maths
    functions are allowed."""
    src = text.strip().replace("^", "**")
    try:
        tree = ast.parse(src, mode="eval")
    except SyntaxError as e:
        raise ValueError(f"cannot parse equation {text!r}") from e
    for node in ast.walk(tree):
        if not isinstance(node, _NODES):
            raise ValueError(f"equation {text!r} uses unsupported syntax ({type(node).__name__})")
        if isinstance(node, ast.Name) and node.id not in names and node.id not in _FUNCS:
            raise ValueError(f"equation {text!r} uses unknown name {node.id!r}")
        if isinstance(node, ast.Call) and (node.keywords or not isinstance(node.func, ast.Name)):
            raise ValueError(f"equation {text!r} makes an unsupported call")
        if isinstance(node, ast.Constant) and not isinstance(node.value, (int, float)):
            raise ValueError(f"equation {text!r} contains a non-number")
    code = compile(tree, "<equation>", "eval")
    return lambda env: eval(code, {"__builtins__": {}}, {**_FUNCS, **env})


def _interpolate(points: list[tuple[float, float]], x: float) -> float:
    if x <= points[0][0]:
        return points[0][1]
    for (x0, y0), (x1, y1) in zip(points, points[1:]):
        if x <= x1:
            return y0 if x1 == x0 else y0 + (y1 - y0) * (x - x0) / (x1 - x0)
    return points[-1][1]


def _auto_digits(lo, hi) -> int:
    if lo is None or hi is None:
        return 1
    span = abs(hi - lo)
    return 0 if span >= 200 else 1 if span >= 10 else 2


# ---------------------------------------------------------------------------


@dataclass
class Param:
    """One value in the data packet."""
    key: str
    name: str
    units: str = ""
    offset: int = 0              # byte offset within the data packet
    bits: int = 8
    signed: bool = False
    lsb_first: bool = False
    scale: float = 1.0           # value = raw * scale + add, unless an equation is given
    add: float = 0.0
    equation: str | None = None
    var: str = "X"               # the equation's name for this value's raw number
    refs: dict = field(default_factory=dict)   # other equation variables -> key of the param they are
    lookup: list | None = None   # [(input, output), ...], applied after the equation
    lo: float | None = None      # display range
    hi: float | None = None
    digits: int | None = None
    slot: str | None = None      # dash position: rpm, ect, batt, ...
    note: str = ""
    mask: int | None = None      # keep only these bits of the raw number (e.g. 15 for a switch nibble)
    labels: dict | None = None   # value -> text shown instead of the number, e.g. {"6": "P"}

    def __post_init__(self):
        if self.labels:
            self.labels = {str(int(float(k))): str(v) for k, v in self.labels.items()}
        if self.bits not in (8, 16, 24, 32):
            raise ValueError(f"{self.name}: size must be 8, 16, 24 or 32 bits, not {self.bits}")
        if self.offset < 0:
            raise ValueError(f"{self.name}: negative offset")
        self._fn = compile_equation(self.equation, {self.var, *self.refs}) if self.equation else None
        if self.lookup:
            self.lookup = sorted((float(a), float(b)) for a, b in self.lookup)
        if self.lo is not None and self.hi is not None and self.lo > self.hi:
            self.lo, self.hi = self.hi, self.lo
        if self.digits is None:
            self.digits = _auto_digits(self.lo, self.hi)

    @property
    def nbytes(self) -> int:
        return self.bits // 8

    def raw_range(self) -> tuple[int, int]:
        n = 1 << self.bits
        return (-(n >> 1), (n >> 1) - 1) if self.signed else (0, n - 1)

    def raw(self, packet: bytes) -> int | None:
        end = self.offset + self.nbytes
        if end > len(packet):
            return None
        raw = int.from_bytes(packet[self.offset:end], "little" if self.lsb_first else "big",
                             signed=self.signed)
        return raw & self.mask if self.mask is not None else raw

    def convert(self, raw: int, others: dict | None = None) -> float | None:
        if self._fn is not None:
            env = {self.var: raw}
            for name, key in self.refs.items():
                v = (others or {}).get(key)
                if v is None:
                    return None
                env[name] = v
            try:
                x = float(self._fn(env))
            except (ArithmeticError, ValueError, TypeError):
                return None
        else:
            x = raw * self.scale + self.add
        if self.lookup:
            x = _interpolate(self.lookup, x)
        return x if math.isfinite(x) else None

    def to_bytes(self, raw: int) -> bytes:
        return raw.to_bytes(self.nbytes, "little" if self.lsb_first else "big", signed=self.signed)

    def encode(self, value: float) -> int | None:
        """The raw number whose conversion lands nearest `value` (for the simulator)."""
        if self.refs:
            return None
        lo, hi = self.raw_range()
        if self.mask is not None:
            hi = min(hi, self.mask)
        if self._fn is None and not self.lookup and self.scale:
            return max(lo, min(hi, round((value - self.add) / self.scale)))
        a, b = lo, hi
        fa, fb = self.convert(a), self.convert(b)
        if fa is None or fb is None:
            return None
        rising = fb >= fa
        while b - a > 1:
            m = (a + b) // 2
            fm = self.convert(m)
            if fm is None:
                return None
            if (fm < value) == rising:
                a = m
            else:
                b = m
        return a if abs(self.convert(a) - value) <= abs(self.convert(b) - value) else b


@dataclass
class Flag:
    """One on/off bit (or bit group) in the data packet."""
    key: str
    name: str
    offset: int
    mask: int
    value: int | None = None     # on when (raw & mask) == value; defaults to mask
    on: str = "ON"
    off: str = "OFF"
    alarm: bool | None = None    # True: "on" is the bad state; False: "off" is

    def __post_init__(self):
        if self.value is None:
            self.value = self.mask

    @property
    def nbytes(self) -> int:
        return max(1, (self.mask.bit_length() + 7) // 8)

    def state(self, packet: bytes) -> bool | None:
        end = self.offset + self.nbytes
        if end > len(packet):
            return None
        return (int.from_bytes(packet[self.offset:end], "big") & self.mask) == self.value


@dataclass
class Definition:
    name: str
    source: str
    ecu_id: int
    request: bytes                       # whole data-stream request frame, checksum included
    params: list[Param]
    flags: list[Flag] = field(default_factory=list)
    connect: list[Step] = field(default_factory=list)
    disconnect: list[Step] = field(default_factory=list)
    poll_prefix: list[Step] = field(default_factory=list)   # sent before every request
    data_start: int = 3                  # byte of the reply frame where the packet starts
    packet_size: int | None = None
    reply_length: int | None = None      # whole reply frame, if the definition knows it
    reply_timeout: float = 0.5
    verified: bool = False
    badge: str = ""                      # short status for the dash header
    notes: str = ""
    warnings: list[str] = field(default_factory=list)

    def packet(self, frame: bytes) -> bytes:
        end = len(frame) - 1
        if self.packet_size is not None:
            end = min(end, self.data_start + self.packet_size)
        return bytes(frame[self.data_start:end])

    def decode(self, frame: bytes) -> tuple[dict, dict]:
        pkt = self.packet(frame)
        values: dict[str, float | None] = {}
        later = []
        for p in self.params:
            raw = p.raw(pkt)
            if raw is None:
                values[p.key] = None
            elif p.refs:
                later.append((p, raw))
            else:
                values[p.key] = p.convert(raw)
        for p, raw in later:
            values[p.key] = p.convert(raw, values)
        return values, {f.key: f.state(pkt) for f in self.flags}


# ---------------------------------------------------------------------------
# Dash slots: where a value goes on the dash, guessed from its title for ADX files

SLOTS = ["rpm", "idle_target", "vss", "ect", "iat", "batt", "tps", "maf", "map", "spark",
         "knock", "iac", "injpw", "afr", "o2_l", "o2_r", "stft_l", "stft_r", "ltft_l", "ltft_r",
         "runtime", "prom_id"]

_DEG_C = r"^\s*(°|deg\.?\s*)?c\s*$|celsius"
_SLOT_RULES = [
    # slot, title pattern, title exclusions, preferred units
    ("idle_target", r"desired idle|idle target|target idle|desired rpm", None, None),
    ("rpm", r"engine speed|\brpm\b", r"desired|target|idle", None),
    ("vss", r"vehicle speed|wheel speed|road speed|\bvss\b|\bspeed\b", r"engine|fan|idle|desired", r"km|kph"),
    ("ect", r"coolant|\bect\b|\bcts\b", r"volt|\bv\b", _DEG_C),
    ("iat", r"intake air|\biat\b|\bmat\b|manifold air temp|air temp", r"volt|\bv\b", _DEG_C),
    ("batt", r"battery|system volt|ignition volt|\bbatt|supply volt", r"ref", None),
    ("tps", r"throttle|\btps\b", r"desired|close|learn|volt", r"%"),
    ("maf", r"\bmaf\b|air ?flow|mass air", r"freq|hz|volt|fail", r"g/?s|gm/?s|gram"),
    ("map", r"\bmap\b|manifold abs|manifold press|boost", r"volt", r"kpa"),
    ("knock", r"knock retard|\bknock\b", r"count|volt|sensor|activ", None),
    ("spark", r"spark|advance|timing", r"knock|retard|ref", None),
    ("iac", r"\biac\b|idle air", r"desired|target|max|min", None),
    ("injpw", r"pulse ?width|inj(ector)? ?pw|\bbpw\b|\bpw\b", r"volt", None),
    ("afr", r"\bafr\b|air.?fuel", r"desired|target", None),
    ("o2", r"\bo2\b|oxygen", r"cross|count|xcount|ready|status|switch|heater", None),
    ("stft", r"\bint\b|integrator|stft|short ?term", r"change|var|enable", None),
    ("ltft", r"\bblm\b|ltft|long ?term|block learn", r"cell|var|enable|change", None),
    ("runtime", r"run ?time|engine run", r"crank", None),
    ("prom_id", r"prom id|eprom id|cal(ibration)? id", None, None),
]
_SIDED = {"o2", "stft", "ltft"}
_RIGHT = re.compile(r"\b(rh|right|bank ?2|b2)\b", re.I)


def assign_slots(params: list[Param]) -> None:
    """Give unslotted params a dash slot from their titles. Values whose units
    match a slot's preferred units (e.g. °C over °F) win the slot."""
    taken = {p.slot for p in params if p.slot}
    for strict in (True, False):
        for p in params:
            if p.slot:
                continue
            for slot, pattern, exclude, units in _SLOT_RULES:
                if not re.search(pattern, p.name, re.I) or (exclude and re.search(exclude, p.name, re.I)):
                    continue
                if strict and units and not re.search(units, p.units or "", re.I):
                    break
                if slot in _SIDED:
                    slot = f"{slot}_{'r' if _RIGHT.search(p.name) else 'l'}"
                if slot not in taken:
                    p.slot = slot
                    taken.add(slot)
                break


def _slug(text: str, taken: set[str]) -> str:
    base = re.sub(r"[^a-z0-9]+", "_", text.lower()).strip("_") or "value"
    key, n = base, 2
    while key in taken:
        key, n = f"{base}_{n}", n + 1
    taken.add(key)
    return key


# ---------------------------------------------------------------------------
# JSON definitions


def _frame(text: str) -> bytes:
    data = parse_hex(text)
    if not is_frame(data):
        data = with_checksum(data)
    if not is_frame(data):
        raise ValueError(f"{text!r} is not a well-formed ALDL frame (check its length byte)")
    return data


def _json_steps(items) -> list[Step]:
    steps = []
    for it in items or []:
        if "send" in it:
            steps.append(Step("send", _frame(it["send"])))
        elif "pause_ms" in it:
            steps.append(Step("pause", seconds=it["pause_ms"] / 1000))
        elif "listen_ms" in it:
            steps.append(Step("listen", seconds=it["listen_ms"] / 1000))
        else:
            raise ValueError(f"unknown step {it!r}: use send, pause_ms or listen_ms")
    return steps


_PARAM_FIELDS = {"key", "name", "units", "offset", "bits", "signed", "lsb_first", "scale", "add",
                 "equation", "var", "refs", "lookup", "lo", "hi", "digits", "slot", "note", "mask", "labels"}


def load_json(path: Path) -> Definition:
    d = json.loads(Path(path).read_text(encoding="utf-8"))
    params = []
    for item in d["params"]:
        unknown = set(item) - _PARAM_FIELDS
        if unknown:
            raise ValueError(f"param {item.get('name')!r}: unknown field(s) {sorted(unknown)}")
        params.append(Param(**item))
    flags = [Flag(**f) for f in d.get("flags", [])]
    request = _frame(d["request"])
    ecu = d.get("ecu_id", request[0])
    ecu = int(ecu, 0) if isinstance(ecu, str) else int(ecu)
    return Definition(
        name=d.get("name", Path(path).stem), source=Path(path).name,
        ecu_id=ecu, request=request, params=params, flags=flags,
        connect=_json_steps(d.get("connect")), disconnect=_json_steps(d.get("disconnect")),
        poll_prefix=_json_steps(d.get("poll_prefix")),
        data_start=d.get("data_start", 3), packet_size=d.get("packet_size"),
        reply_length=d.get("reply_length"), reply_timeout=d.get("reply_timeout_ms", 500) / 1000,
        verified=bool(d.get("verified", False)), badge=d.get("badge", ""), notes=d.get("notes", ""))


# ---------------------------------------------------------------------------
# TunerPro RT .adx definitions


def _num(text, default=None):
    if text is None or not str(text).strip():
        return default
    s = str(text).strip()
    if s.lower().startswith(("0x", "-0x")):
        return int(s, 16)
    try:
        return int(s)
    except ValueError:
        return float(s)


def _text(el, tag):
    child = el.find(tag)
    return child.text.strip() if child is not None and child.text else None


def load_adx(path: Path) -> Definition:
    path = Path(path)
    data = path.read_bytes()
    try:
        root = ET.fromstring(data)
    except ET.ParseError:
        text = re.sub(r"^\s*<\?xml[^>]*\?>", "", data.decode("latin-1"))
        root = ET.fromstring(text)
    if root.tag != "ADXFORMAT":
        raise ValueError(f"{path.name} is not a TunerPro ADX file")
    header = root.find("ADXHEADER")
    if header is None:
        raise ValueError(f"{path.name} has no ADXHEADER")
    warnings: list[str] = []
    defaults = header.find("DEFAULTS")
    da = defaults.attrib if defaults is not None else {}
    def_bits = _num(da.get("datasizeinbits"), 8)
    def_signed = da.get("signed") == "1"
    def_lsb = da.get("lsbfirst") == "1"
    baud = _num(_text(header, "baud"), 8192)
    if baud != 8192:
        warnings.append(f"ADX says {baud} baud; this tool talks 8192")

    index = {}
    for el in root.iter():
        if el.tag in ("ADXCSENDCOMMAND", "ADXCLISTENPACKET", "ADXCLISTENSILENCE", "ADXMACRO"):
            for k in (el.get("id"), el.get("idhash")):
                if k:
                    index[k.lower()] = el

    def expand(ref: str, depth: int = 0) -> list[Step]:
        if depth > 8:
            raise ValueError("ADX macros nest too deeply")
        el = index.get((ref or "").lower())
        if el is None:
            raise ValueError(f"ADX refers to a command it does not define: {ref!r}")
        if el.tag == "ADXMACRO":
            out = []
            for _ in range(int(el.get("repeatcount") or 1)):
                for node in el.findall("NODE"):
                    sub = expand(node.get("commandID") or node.get("commandid") or "", depth + 1)
                    out += sub * int(node.get("repeatcount") or 1)
            return out
        if el.tag == "ADXCSENDCOMMAND":
            b = parse_hex(_text(el, "bytestring") or "")
            if el.find("SNDCMDCHECKSUM") is not None:
                b = with_checksum(b)
            return [Step("send", b)]
        if el.tag == "ADXCLISTENPACKET":
            reply = {"body": _num(_text(el, "packetbodylength"), -1),
                     "start": _num(_text(el, "packetoffsetinbody"), -1),
                     "size": _num(_text(el, "packetsize"), 0)}
            return [Step("listen", seconds=_num(_text(el, "listentimeout"), 400) / 1000, reply=reply)]
        return [Step("pause", seconds=_num(_text(el, "totaltimeout"), 50) / 1000)]   # ADXCLISTENSILENCE

    monitor = _text(header, "monitorcmd")
    if not monitor:
        raise ValueError(f"{path.name} has no monitor command, so no data stream to poll")
    # The monitor macro is what TunerPro loops on.  Its first send that is
    # answered by a data packet is the request; anything before it is re-sent
    # ahead of every request, as TunerPro would.
    request = reply = None
    timeout, prefix, extra, last_send = 0.5, [], 0, None
    for st in expand(monitor):
        is_data = st.kind == "listen" and st.reply and st.reply["size"] > 0
        if request is None:
            sends = [i for i, s in enumerate(prefix) if s.kind == "send"]
            if is_data and sends:
                i = sends[-1]
                request, reply, timeout = prefix[i].data, st.reply, st.seconds
                del prefix[i]
            else:
                prefix.append(st)
        elif st.kind == "send":
            last_send = st.data
        elif is_data and last_send not in (None, request):
            extra += 1
    if request is None:
        raise ValueError(f"{path.name}: the monitor command never asks for a data packet")
    if extra:
        warnings.append(f"The ADX polls {extra + 1} messages; only the first ({request.hex(' ').upper()}) is used")

    connect_ref = _text(header, "connectcmd")
    connect = expand(connect_ref) if connect_ref else []
    disconnect, seen = [], set()
    for st in connect:   # undo every Mode 8 the connect sequence sent
        d = st.data
        if st.kind == "send" and len(d) >= 4 and d[2] == MODE_SILENCE and d[0] not in seen:
            seen.add(d[0])
            disconnect += [Step("send", build_frame(d[0], MODE_RESUME)), Step("pause", seconds=0.05)]

    lookups = {}
    for el in root.iter("ADXLOOKUPTABLE"):
        pts = [(_num(e.get("input"), 0), _num(e.get("output"), 0)) for e in el.findall("tableentry")]
        if pts:
            lookups[(el.get("idhash") or "").lower()] = pts

    raw_values, key_of, taken = [], {}, set()
    for el in root.iter("ADXVALUE"):
        title = (el.get("title") or el.get("id") or "value").strip()
        key = _slug(title, taken)
        for k in (el.get("idhash"), el.get("id")):
            if k:
                key_of[k.lower()] = key
        raw_values.append((el, title, key))

    params = []
    for el, title, key in raw_values:
        offset = _num(_text(el, "packetoffset"))
        if offset is None:
            warnings.append(f"Skipped '{title}': no packet offset")
            continue
        m = el.find("MATH")
        equation = (m.get("equation") if m is not None else None) or "X"
        var, refs, missing = "X", {}, None
        for v in (m.findall("VAR") if m is not None else []):
            vid = v.get("varID") or v.get("varid") or "X"
            if (v.get("type") or "native").lower() == "native":
                var = vid
                continue
            target = next((val.lower() for k, val in v.attrib.items()
                           if k.lower() not in ("varid", "type") and val.lower() in key_of), None)
            if target is None:
                missing = vid
            else:
                refs[vid] = key_of[target]
        if missing:
            warnings.append(f"Skipped '{title}': its equation uses {missing}, which isn't a value in the file")
            continue
        lookup = None
        lk = m.get("lookupidhash") if m is not None else None
        if lk:
            lookup = lookups.get(lk.lower())
            if lookup is None:
                warnings.append(f"'{title}': lookup table {lk} not found, showing the plain equation")
        rng = el.find("range")
        lo = _num(rng.get("low")) if rng is not None else None
        hi = _num(rng.get("high")) if rng is not None else None
        signed_text, lsb_text = _text(el, "signed"), _text(el, "lsbfirst")
        try:
            params.append(Param(
                key=key, name=title, units=_text(el, "units") or "", offset=offset,
                bits=_num(_text(el, "sizeinbits"), def_bits),
                signed=def_signed if signed_text is None else signed_text not in ("0", "false"),
                lsb_first=def_lsb if lsb_text is None else lsb_text not in ("0", "false"),
                equation=equation, var=var, refs=refs, lookup=lookup, lo=lo, hi=hi))
        except ValueError as e:
            warnings.append(f"Skipped '{title}': {e}")
    assign_slots(params)

    flags = []
    for el in root.iter("ADXBITMASK"):
        title = (el.get("title") or el.get("id") or "flag").strip()
        offset, operand = _num(_text(el, "packetoffset")), _num(_text(el, "operand"))
        if offset is None or not operand:
            continue
        if (_text(el, "bitop") or "AND").upper() != "AND":
            warnings.append(f"Skipped flag '{title}': only AND bitmasks are supported")
            continue

        def is_red(tag):
            c = el.find(tag)
            colour = _num(c.get("color"), 0) if c is not None else 0
            return (colour & 0xFF) > 0x80 and ((colour >> 8) & 0xFF) < 0x80

        alarm = True if is_red("ALARMONSET") else False if is_red("ALARMONNOTSET") else None
        flags.append(Flag(key=_slug(title, taken), name=title, offset=offset, mask=operand,
                          value=_num(_text(el, "result"), operand),
                          on=_text(el, "truestring") or "ON", off=_text(el, "falsestring") or "OFF",
                          alarm=alarm))

    name = _text(header, "userversion") or path.stem
    return Definition(
        name=name, source=path.name, ecu_id=request[0], request=request, params=params, flags=flags,
        connect=connect, disconnect=disconnect, poll_prefix=prefix,
        data_start=reply["start"] if reply["start"] >= 0 else 3,
        packet_size=reply["size"] or None,
        reply_length=reply["body"] if reply["body"] > 0 else None,
        reply_timeout=max(timeout, 0.3), verified=True,
        notes=(_text(header, "desc") or "").replace("\r", ""), warnings=warnings)


def load_definition(path) -> Definition:
    path = Path(path)
    suffix = path.suffix.lower()
    if suffix == ".adx":
        return load_adx(path)
    if suffix == ".json":
        return load_json(path)
    raise ValueError(f"{path.name}: definitions must be .json or TunerPro .adx")
