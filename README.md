# VTDash: VT Commodore V6 ALDL dash and logger

A live dash in your browser and a CSV log, read from the Delco ECU of a VT
Commodore V6 Ecotec over an FTDI ALDL cable. It only reads: nothing is ever
written to the ECU.

Written for and checked on a 02/2000 VT V6 Ecotec running calibration
**CXWB1931** (mask $A5, PROM ID 8708). Other $A5 calibrations use the same or a
very similar data stream; see [The byte map](#the-byte-map).

The only dependency is [pyserial](https://pypi.org/project/pyserial/), and the
dash runs offline, served by the laptop itself.

## Setting up

1. Install Python 3.9 or newer ([python.org](https://www.python.org/downloads/),
   tick "Add python.exe to PATH").
2. Download or clone this repository, then double-click `setup.bat` once while
   online. It installs pyserial and runs the tests.
3. Plug in the FTDI ALDL cable. Windows normally installs its driver by itself;
   `python vtdash.py --list-ports` should then show it marked `<- FTDI`.

On Linux or macOS, `pip install pyserial` and run `python3 vtdash.py`.

## Using it in the car

1. Plug the cable into the laptop and the diagnostic plug, and run
   `run_dash.bat` (or `python vtdash.py`). The dash opens at
   <http://127.0.0.1:8192/>. It doesn't talk to the car yet.
2. **Start the engine, then tap Connect** (or press **C**). To talk to the ECU
   the logger quietens the body control module (Mode 8), and doing that while
   cranking can upset the immobiliser.
3. Each connection is logged to a new file, `logs\vt_YYYYMMDD_HHMMSS.csv`.
4. **Disconnect** (or Ctrl+C in the console window) hands the bus back to the
   body control module (Mode 9). The dash also hands it back by itself if the
   engine stops, stalls or is cranked, if the key is turned off, or if the ECU
   stops answering, and it only re-sends Mode 8 while the engine is running.
   Tap Connect again once the engine is running.

Connecting with the key on and the engine off works, for checks like the
throttle sensor voltage; the dash then reminds you to disconnect before
starting the engine. `--auto-connect` connects straight away at start-up, for
when the engine is already running.

**Have a passenger work the laptop.** The dash isn't meant for the driver to
look at. Press **M** (or the Mark button) to drop a marker into the log the
moment something happens, so it's easy to find later.

No car handy? `run_sim.bat` runs the same dash and log against a simulated car.

## The byte map

`definitions\vt_v6_a5_provisional.json` says which byte of the ECU's data
stream means what.

- **Positions** were read out of the CXWB1931 firmware itself: the Mode 1
  message 0 table at $5C5B lists the RAM address sent in each of the 66 data
  bytes. Each value's `note` gives that address. CXWL sends the same table;
  older $A5 calibrations (CDUS, CDUT, CFYY) differ only at bytes 58-59.
- **Scalings** were worked out from logs on the car and checked against it:
  RPM matches the tacho, MAF and air per cylinder agree with each other within
  2%, and spark advance agrees with the calibration's own spark tables.

| Data bytes | Value | Scaling |
|---|---|---|
| 0-1 | Engine speed | rpm |
| 2-3 | Desired idle | rpm |
| 5 / 7 | Coolant / intake air temp | x0.75 - 40 °C |
| 10-11 | Mass air flow | /16 g/s |
| 18-19 | Injector pulse width | /65.536 ms |
| 28 | Commanded air/fuel ratio (likely, not proven) | x0.1 |
| 36-37 | PROM ID | CXWB1931 = 8708 |
| 38 | Air per cylinder | x4 mg |
| 43-44 | Spark advance | signed, x90/256 degrees, **no** offset |
| 61 | Engine load, raw (follows air per cylinder) | not known |
| 64 | Gear selector switch, low 4 bits (the dash's P R N D 3 2 1 strip) | P 06, R 0A, N 03, D 09; 3/2/1 not known yet |

Still open: bytes 57-60, 62, 63 and 65 are unidentified (they didn't change with
AC, lights, demister, steering lock, revs or P/R/D), and byte 28 is only a
likely reading. The status bytes' notes say which bits have been seen to move.

Other definitions: a TunerPro **.adx** file loads directly,
`python vtdash.py --def YourFile.adx`.

Every log row keeps the raw frame (`frame_hex`), so any log can be re-decoded
later with a better definition:

    python vtdash.py --redecode logs\vt_20261215_115755.csv --def definitions\YourFile.adx

The **Raw bytes** view (press **R**) shows the data packet live, lights up bytes
as they change, and shows on hover what each byte is mapped to.

## Protocol notes

- 8192 baud, 8N1, one half-duplex wire. The cable echoes everything it sends;
  VTDash expects and discards the echo.
- Frame: `[id][0x55 + count of bytes before the checksum][mode][data][checksum]`,
  and the whole frame sums to 0 mod 256. ECU id `F5`, body control module `F1`.
- Request data: `F5 57 01 00 B3`. Quieten the body control module:
  `F1 56 08 B1` (sent 3 times). Hand the bus back: `F1 56 09 B0`.
- Reply: 70 bytes, `F5 98 01`, then 66 data bytes, then the checksum. Data
  byte 0 is frame byte 3.

## First time on a car

    python vtdash.py --sniff      listens to the bus for 10 s, transmits nothing
    python vtdash.py --probe      quietens the bus, asks the ECU for 5 frames, prints them

## Options

    --port COM5        use this port instead of finding the FTDI cable
    --def FILE         definition (.json or TunerPro .adx)
    --sim              simulated car
    --auto-connect     connect at start-up instead of waiting for Connect
    --no-log           don't write a CSV
    --lan              also serve the dash to a phone or tablet on the same network
    --http-port N      dash web port (default 8192)
    --list-ports       list serial ports

Faster updates: in Device Manager, open the FTDI port's Properties, then Port
Settings, then Advanced, and set **Latency Timer** to 1 or 2 ms (the default is 16).

## Example logs

`logs\` holds the first logs from the car: a cold start warming to about 83 °C
at idle. New logs stay on your machine: `logs/` is in `.gitignore`. They also caught a fault: an accelerator cable that didn't let the
throttle fully close. The throttle position sensor sat at 0.53 V instead of
0.45 V, the ECU treated the throttle as open and held the idle about 500 rpm
above its target.

## Files

    vtdash.py        dash server, logger, sniff/probe/redecode tools
    aldl.py          ALDL framing, the link that polls the ECU, the simulated car
    definition.py    loads JSON and TunerPro ADX definitions
    web\dash.html    the dash page
    definitions\     byte maps
    logs\            CSV logs
    tests\           python -m unittest discover -s tests

Stock ECU bins and TunerPro XDFs aren't included: they're other people's work.
Look for them on [pcmhacking.net](https://pcmhacking.net/).
