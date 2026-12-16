"""Run with:  python -m unittest discover -s tests   (from the VTDash folder)"""
import csv
import json
import random
import sys
import tempfile
import threading
import time
import types
import unittest
import urllib.error
import urllib.request
from pathlib import Path
from unittest import mock

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from aldl import ALDLLink, FrameParser, SimulatedPort, build_frame, is_frame, parse_hex  # noqa: E402
from definition import compile_equation, load_definition  # noqa: E402

PROVISIONAL = ROOT / "definitions" / "vt_v6_a5_provisional.json"

ADX = """<ADXFORMAT version="1.01">
  <ADXHEADER>
    <flags>0x01</flags>
    <userversion>Test $A5</userversion>
    <baud>8192</baud>
    <DEFAULTS datasizeinbits="8" sigdigits="2" outputtype="3" baud="0" signed="0" lsbfirst="0" float="0" />
    <connectcmd>connectcommand</connectcmd>
    <monitorcmd>MON</monitorcmd>
  </ADXHEADER>
  <ADXCSENDCOMMAND id="silence_bcm" idhash="0x11111111" title="Mode 8 BCM">
    <SNDCMDCHECKSUM type="2" />
    <bytestring size="0x3">F15608</bytestring>
  </ADXCSENDCOMMAND>
  <ADXCLISTENSILENCE id="50ms" idhash="0x22222222" title="pause">
    <silencelen>0</silencelen>
    <totaltimeout>50</totaltimeout>
  </ADXCLISTENSILENCE>
  <ADXCSENDCOMMAND id="REQ" idhash="0x33333333" title="Mode 1 Send">
    <bytestring size="0x5">F5570100B3</bytestring>
  </ADXCSENDCOMMAND>
  <ADXCLISTENPACKET id="REQRE" idhash="0x44444444" title="Mode 1 Reply" flags="0x00000005">
    <listentimeout>400</listentimeout>
    <packetbodylength>14</packetbodylength>
    <packetoffsetinbody>3</packetoffsetinbody>
    <packetsize>10</packetsize>
  </ADXCLISTENPACKET>
  <ADXMACRO id="connectcommand" idhash="0x55555555" title="Connect" repeatcount="2">
    <NODE commandID="silence_bcm" repeatcount="1" />
    <NODE commandID="50ms" repeatcount="1" />
  </ADXMACRO>
  <ADXMACRO id="MON" idhash="0x66666666" title="Monitor" repeatcount="1">
    <NODE commandID="REQ" repeatcount="1" />
    <NODE commandID="REQRE" repeatcount="1" />
  </ADXMACRO>
  <ADXVALUE id="1" idhash="0xA0000001" title="Engine Speed">
    <units>RPM</units>
    <packetoffset>0x00</packetoffset>
    <range low="0.000000" high="6375.000000" />
    <MATH equation="X * 25.000000 + 0.000000"><VAR varID="X" type="native" /></MATH>
  </ADXVALUE>
  <ADXVALUE id="2" idhash="0xA0000002" title="Coolant Temp">
    <units>°C</units>
    <packetoffset>0x01</packetoffset>
    <range low="-40.000000" high="151.000000" />
    <MATH equation="X * 0.750000 + -40.000000"><VAR varID="X" type="native" /></MATH>
  </ADXVALUE>
  <ADXVALUE id="3" idhash="0xA0000003" title="Coolant Temp (F)">
    <units>F</units>
    <packetoffset>0x01</packetoffset>
    <MATH equation="(X * 0.75 - 40) * 1.8 + 32"><VAR varID="X" type="native" /></MATH>
  </ADXVALUE>
  <ADXVALUE id="4" idhash="0xA0000004" title="Run Time">
    <units>Seconds</units>
    <packetoffset>0x02</packetoffset>
    <sizeinbits>16</sizeinbits>
    <MATH equation="X"><VAR varID="X" type="native" /></MATH>
  </ADXVALUE>
  <ADXVALUE id="5" idhash="0xA0000005" title="Oil Temp">
    <units>C</units>
    <packetoffset>0x04</packetoffset>
    <MATH equation="X" lookupidhash="0xB0000001"><VAR varID="X" type="native" /></MATH>
  </ADXVALUE>
  <ADXLOOKUPTABLE id="lt" idhash="0xB0000001" title="Oil">
    <inputtype>1</inputtype><outputtype>3</outputtype><lookupmode>0</lookupmode><entrycount>2</entrycount>
    <tableentry input="0.000000" output="150.000000" />
    <tableentry input="255.000000" output="-40.000000" />
  </ADXLOOKUPTABLE>
  <ADXBITMASK id="9" idhash="0xC0000001" title="Closed Loop">
    <parentcmdidhash>0x00000000</parentcmdidhash>
    <truestring>CLOSED</truestring>
    <falsestring>OPEN</falsestring>
    <ALARMONSET color="0x0000FF00" />
    <ALARMONNOTSET color="0x000000FF" />
    <packetoffset>0x05</packetoffset>
    <operand>0x00000080</operand>
    <bitop>AND</bitop>
    <result>0x00000080</result>
  </ADXBITMASK>
</ADXFORMAT>
"""


class Framing(unittest.TestCase):
    def test_known_frames(self):
        self.assertEqual(build_frame(0xF5, 0x01, b"\x00"), parse_hex("F5 57 01 00 B3"))
        self.assertEqual(build_frame(0xF4, 0x01, b"\x00"), parse_hex("F4570100B4"))
        self.assertEqual(build_frame(0xF1, 0x08), parse_hex("F1 56 08 B1"))
        self.assertEqual(build_frame(0xF1, 0x09), parse_hex("0xF1,0x56,0x09,0xB0"))
        self.assertTrue(is_frame(parse_hex("F5 57 01 00 B3")))
        self.assertFalse(is_frame(parse_hex("F5 57 01 00 B4")))

    def test_parser_with_echo_chatter_noise_and_chunks(self):
        req = parse_hex("F5 57 01 00 B3")
        chatter = build_frame(0xF1, 0x00, b"\x41\x10\x00")
        reply = build_frame(0xF5, 0x01, bytes(range(60)))
        stream = b"\x13\x00\xFF" + req + chatter + reply + chatter
        rng = random.Random(7)
        for _ in range(50):
            p, frames, i = FrameParser(), [], 0
            while i < len(stream):
                n = rng.randint(1, 9)
                frames += p.feed(stream[i:i + n])
                i += n
            frames += p.flush()
            self.assertEqual(frames, [req, chatter, reply, chatter])
            self.assertEqual(p.junk_bytes, 3)

    def test_parser_recovers_from_a_long_bogus_length(self):
        reply = build_frame(0xF5, 0x01, bytes(range(60)))
        p = FrameParser()
        self.assertEqual(p.feed(b"\xF5\xFF" + reply), [])   # head claims 173 bytes: wait
        self.assertEqual(p.flush(), [reply])                # bus went quiet: give up on it


class Equations(unittest.TestCase):
    def test_arithmetic(self):
        f = compile_equation("X * 0.75 + -40", {"X"})
        self.assertAlmostEqual(f({"X": 160}), 80)
        self.assertEqual(compile_equation("(X & 0x0F) ^ 2", {"X"})({"X": 0x13}), 9)

    def test_refuses_code(self):
        for bad in ("__import__('os')", "X.__class__", "open('x')", "[X]", "'a'", "lambda: 1", "Y + 1"):
            with self.assertRaises(ValueError, msg=bad):
                compile_equation(bad, {"X"})


class Adx(unittest.TestCase):
    def setUp(self):
        self.dir = tempfile.TemporaryDirectory()
        path = Path(self.dir.name) / "test.adx"
        path.write_text(ADX, encoding="utf-8")
        self.d = load_definition(path)

    def tearDown(self):
        self.dir.cleanup()

    def test_commands(self):
        d = self.d
        self.assertEqual(d.request, parse_hex("F5 57 01 00 B3"))
        self.assertEqual(d.ecu_id, 0xF5)
        self.assertEqual((d.data_start, d.packet_size, d.reply_length), (3, 10, 14))
        sends = [s.data for s in d.connect if s.kind == "send"]
        self.assertEqual(sends, [parse_hex("F1 56 08 B1")] * 2)
        self.assertEqual([s.data for s in d.disconnect if s.kind == "send"], [parse_hex("F1 56 09 B0")])
        self.assertEqual(d.poll_prefix, [])
        self.assertEqual(d.warnings, [])

    def test_decode_and_slots(self):
        d = self.d
        packet = bytes([28, 160, 0x01, 0x2C, 255, 0x80, 0, 0, 0, 0])
        frame = build_frame(0xF5, 0x01, packet)
        values, flags = d.decode(frame)
        by_name = {p.name: values[p.key] for p in d.params}
        self.assertEqual(by_name["Engine Speed"], 700)
        self.assertEqual(by_name["Coolant Temp"], 80)
        self.assertAlmostEqual(by_name["Coolant Temp (F)"], 176)
        self.assertEqual(by_name["Run Time"], 300)
        self.assertEqual(by_name["Oil Temp"], -40)
        self.assertEqual(list(flags.values()), [True])
        self.assertIs(d.flags[0].alarm, False)   # red when NOT set: open loop is the alarm
        slots = {p.name: p.slot for p in d.params}
        self.assertEqual(slots["Engine Speed"], "rpm")
        self.assertEqual(slots["Coolant Temp"], "ect")      # °C wins over °F
        self.assertIsNone(slots["Coolant Temp (F)"])
        self.assertEqual(slots["Run Time"], "runtime")


class GearSelector(unittest.TestCase):
    def test_mask_and_labels(self):
        d = load_definition(PROVISIONAL)
        gear = next(p for p in d.params if p.key == "gear")
        self.assertEqual(gear.slot, "gear")
        packet = bytearray(66)
        for raw, label in ((0x06, "P"), (0x0A, "R"), (0x03, "N"), (0x09, "D"), (0x46, "P")):
            packet[64] = raw                        # 0x46: other bits set as well, still Park
            value = d.decode(build_frame(0xF5, 0x01, bytes(packet)))[0]["gear"]
            self.assertEqual(gear.labels.get(str(int(value))), label, hex(raw))
        packet[64] = 0x40                           # key-off: no position
        value = d.decode(build_frame(0xF5, 0x01, bytes(packet)))[0]["gear"]
        self.assertNotIn(str(int(value)), gear.labels)
        self.assertEqual(gear.encode(9), 9)         # the simulator can send Drive

    def test_meta_carries_the_labels(self):
        import vtdash
        args = types.SimpleNamespace(sim=True, no_echo=False, no_log=True, auto_connect=False, port=None)
        meta = vtdash.App(args, load_definition(PROVISIONAL)).meta()
        gear = next(p for p in meta["params"] if p["key"] == "gear")
        self.assertEqual(gear["labels"], {"6": "P", "10": "R", "3": "N", "9": "D"})


class EndToEnd(unittest.TestCase):
    def setUp(self):
        self.d = load_definition(PROVISIONAL)

    def run_link(self, echo):
        port = SimulatedPort(self.d, echo=echo)
        link = ALDLLink(port, self.d)
        time.sleep(0.3)                  # let the pretend BCM chatter first
        link.connect()
        self.assertTrue(port.silenced)
        frames = [link.poll() for _ in range(5)]
        link.disconnect()
        self.assertFalse(port.silenced)
        self.assertTrue(all(frames), f"missed replies: {frames}")
        values = self.d.decode(frames[-1])[0]
        rpm = values["rpm"]
        self.assertTrue(500 < rpm < 7000, rpm)
        self.assertEqual(values["gear"], 6)         # the simulated car starts in Park
        self.assertEqual(len(frames[0]), 70)   # $A5 message 0: 66 data bytes
        return link

    def test_with_echo(self):
        link = self.run_link(echo=True)
        self.assertGreater(link.echoes, 5)
        self.assertGreater(link.other[0xF1], 0)   # heard the BCM before silencing it

    def test_without_echo(self):
        self.assertEqual(self.run_link(echo=False).echoes, 0)

    def test_adx_through_simulator(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "t.adx"
            path.write_text(ADX, encoding="utf-8")
            d = load_definition(path)
        port = SimulatedPort(d)
        link = ALDLLink(port, d)
        link.connect()
        frame = link.poll()
        self.assertIsNotNone(frame)
        self.assertEqual(len(frame), 14)

    def test_log_and_redecode(self):
        import vtdash
        port = SimulatedPort(self.d)
        link = ALDLLink(port, self.d)
        link.connect()
        frame = link.poll()
        values, flags = self.d.decode(frame)
        with tempfile.TemporaryDirectory() as tmp:
            log = vtdash.CsvLog(self.d, Path(tmp))
            log.write({"t": 1.5, "clock": "12:00:00.000", "values": values, "flags": flags,
                       "frame": frame.hex()}, "M1")
            log.close()

            class Args:
                redecode = str(log.path)
            vtdash.redecode(Args, self.d)
            out = log.path.with_name(log.path.stem + "_redecoded.csv")
            with open(log.path, encoding="utf-8-sig") as fa, open(out, encoding="utf-8-sig") as fb:
                a, b = list(csv.reader(fa)), list(csv.reader(fb))
        self.assertEqual(a, b)
        self.assertEqual(a[1][a[0].index("marker")], "M1")
        self.assertIn("Coolant Temp [°C]", a[0])


class EngineOffPort(SimulatedPort):
    """Key on, engine off."""
    def __init__(self, *a, **k):
        super().__init__(*a, **k)
        self.engine.running = False


class SilentPort(SimulatedPort):
    """An ECU that never answers, as with the ignition off."""
    def __init__(self, *a, **k):
        super().__init__(*a, **k)
        self.answering = False


class ConnectButton(unittest.TestCase):
    """The dash talks to the car only between Connect and a hand-back, and never quietens
    the BCM (Mode 8) unless it has just seen the engine running."""

    def setUp(self):
        import vtdash
        self.vtdash = vtdash
        self.d = load_definition(PROVISIONAL)
        self.d.reply_timeout = 0.15   # quicker give-up for the test

    def start(self, auto=False, port_class=None):
        if port_class:
            patcher = mock.patch.object(self.vtdash, "SimulatedPort", port_class)
            patcher.start()
            self.addCleanup(patcher.stop)
        args = types.SimpleNamespace(sim=True, no_echo=False, no_log=True, auto_connect=auto, port=None)
        app = self.vtdash.App(args, self.d)
        t = threading.Thread(target=app.poller, daemon=True)
        t.start()

        def stop():
            app.stopping.set()
            t.join(3)
            app.shutdown()
        self.addCleanup(stop)
        return app

    def wait_for(self, cond, what, timeout=5.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if cond():
                return
            time.sleep(0.02)
        self.fail(f"timed out waiting for {what}")

    def test_waits_for_connect_and_disconnect_hands_the_bus_back(self):
        app = self.start()
        time.sleep(0.5)
        self.assertEqual(app.state, "idle")
        self.assertIsNone(app.link)            # no port opened, nothing sent
        app.request_connect(True)
        self.wait_for(lambda: app.state == "live" and app.link.ok >= 3, "live data")
        port = app.link.port
        self.assertTrue(port.silenced)
        app.request_connect(False)
        self.wait_for(lambda: not port.silenced, "Mode 9 to the BCM")
        self.wait_for(lambda: app.state == "idle", "idle")
        self.assertIn("Disconnected", app.note)

    def test_hands_the_bus_back_when_the_engine_stops(self):
        app = self.start(auto=True)
        self.wait_for(lambda: app.state == "live" and app.link.ok >= 2, "live data")
        port = app.link.port
        port.engine.running = False            # stall
        self.wait_for(lambda: not app.want_connect.is_set(), "the hand-back")
        self.assertIn("engine stopped", app.note)
        self.wait_for(lambda: not port.silenced, "Mode 9 to the BCM")
        ok = app.link.ok
        time.sleep(0.5)
        self.assertEqual(app.link.ok, ok)      # and it doesn't start asking again by itself
        self.assertIs(app.link.port, port)

    def test_engine_off_connection_stays_up(self):
        app = self.start(auto=True, port_class=EngineOffPort)
        self.wait_for(lambda: app.link is not None and app.link.ok >= 5, "frames with the engine off")
        self.assertTrue(app.want_connect.is_set())
        self.assertEqual(app.latest["values"]["rpm"], 0)

    def test_cranking_while_connected_with_the_engine_off_hands_back(self):
        app = self.start(auto=True, port_class=EngineOffPort)
        self.wait_for(lambda: app.link is not None and app.link.ok >= 3, "frames with the engine off")
        port = app.link.port
        sent = port.silence_count
        port.engine.cranking = True
        self.wait_for(lambda: not app.want_connect.is_set(), "the hand-back")
        self.assertIn("cranked", app.note)
        self.wait_for(lambda: not port.silenced, "Mode 9 to the BCM")
        self.assertEqual(port.silence_count, sent)

    def test_key_off_hands_back_without_quietening_again(self):
        app = self.start(auto=True)
        self.wait_for(lambda: app.state == "live" and app.link.ok >= 3, "live data")
        port = app.link.port
        sent = port.silence_count
        port.answering = False                 # key off: the ECU loses power
        self.wait_for(lambda: not app.want_connect.is_set(), "the hand-back")
        self.assertIn("Lost the ECU", app.note)
        self.assertEqual(app.link.timeouts, self.vtdash.LOST_AFTER)
        self.wait_for(lambda: not port.silenced, "Mode 9 to the BCM")
        self.assertEqual(port.silence_count, sent)   # no Mode 8 once the key went off

    def test_quick_restart_hands_back_without_quietening_again(self):
        # Key off and straight back to the starter: a missed reply, then cranking rpm.
        app = self.start(auto=True)
        self.wait_for(lambda: app.state == "live" and app.link.ok >= 3, "live data")
        port = app.link.port
        sent = port.silence_count
        port.answering = False
        self.wait_for(lambda: app.link.timeouts >= 1, "a missed reply")
        port.engine.cranking = True
        port.answering = True
        self.wait_for(lambda: not app.want_connect.is_set(), "the hand-back")
        self.wait_for(lambda: not port.silenced, "Mode 9 to the BCM")
        self.assertEqual(port.silence_count, sent)

    def test_requietens_a_talking_bcm_only_with_the_engine_running(self):
        patcher = mock.patch.object(self.vtdash, "RESILENCE_GAP", 0.3)
        patcher.start()
        self.addCleanup(patcher.stop)
        # Engine off: a BCM that starts talking again is left alone.
        app = self.start(auto=True, port_class=EngineOffPort)
        self.wait_for(lambda: app.link is not None and app.link.ok >= 3, "frames with the engine off")
        port = app.link.port
        sent = port.silence_count
        port.silenced = False
        time.sleep(1.0)
        self.assertEqual(port.silence_count, sent)
        self.assertTrue(app.want_connect.is_set())
        app.request_connect(False)
        self.wait_for(lambda: app.state == "idle", "idle")
        # Engine running: it is quietened again.
        app.request_connect(True)
        self.wait_for(lambda: app.link.port is not port and app.link.ok >= 3, "a new connection")
        app.link.port.engine.running = True
        port = app.link.port
        self.wait_for(lambda: app.latest["values"]["rpm"] > 400, "a running engine")
        sent = port.silence_count
        port.silenced = False
        self.wait_for(lambda: port.silence_count > sent, "Mode 8 again")
        self.assertTrue(app.want_connect.is_set())

    def test_gives_up_when_the_ecu_stops_answering(self):
        app = self.start(auto=True, port_class=SilentPort)
        self.wait_for(lambda: not app.want_connect.is_set(), "giving up")
        self.assertIn("No answer", app.note)
        self.assertEqual(app.link.timeouts, self.vtdash.GIVE_UP_AFTER)
        self.wait_for(lambda: not app.link.port.silenced, "Mode 9 to the BCM")

    def test_connect_endpoint(self):
        from http.server import ThreadingHTTPServer
        args = types.SimpleNamespace(sim=True, no_echo=False, no_log=True, auto_connect=False, port=None)
        app = self.vtdash.App(args, self.d)
        server = ThreadingHTTPServer(("127.0.0.1", 0), self.vtdash.make_handler(app))
        threading.Thread(target=server.serve_forever, daemon=True).start()
        self.addCleanup(server.server_close)
        self.addCleanup(server.shutdown)
        url = f"http://127.0.0.1:{server.server_port}/api/connect"

        def post(body, ctype="application/json"):
            req = urllib.request.Request(url, data=json.dumps(body).encode(), headers={"Content-Type": ctype})
            with urllib.request.urlopen(req, timeout=5) as r:
                return json.load(r)

        self.assertTrue(post({"on": True})["want"])
        self.assertTrue(app.want_connect.is_set())
        self.assertFalse(post({"on": False})["want"])
        with self.assertRaises(urllib.error.HTTPError) as cm:   # a plain form post from another page
            post({"on": True}, ctype="text/plain")
        self.assertEqual(cm.exception.code, 415)
        cm.exception.close()
        self.assertFalse(app.want_connect.is_set())


if __name__ == "__main__":
    unittest.main()
