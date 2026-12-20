#!/usr/bin/env python3
"""
RaspberripiPhotos.py - Lightridge HS SLI payload camera
Raspberry Pi 5 + Witty Pi 5 HAT+ + Pi camera, talking to the RP2040 sensor board.

What it does
* Keeps the camera running and waits for launch. Launch is detected two ways
  (whichever comes first):
    - the RP2040's GPIO13 line goes HIGH (wired to LAUNCH_GPIO below), or
    - the RP2040 sends a "$E,...,LAUNCH" message over the UART.
* From launch it saves 4K JPEG photos at CAPTURE_HZ, until the RP2040 reports
  LANDED (+ STOP_AFTER_LANDED_S) or MAX_RECORD_S has passed.
* If the RP2040 decides the launch was false (ABORT message, GPIO13 back LOW),
  recording stops, the photos taken are kept, and it waits for launch again.
* Every photo carries the newest sensor data in its EXIF metadata:
    - DateTimeOriginal + SubSecTimeOriginal: unified flight clock,
    - GPS tags: latitude, longitude, altitude, satellites,
    - UserComment: JSON with every sensor value, flight state and flags.
* Also writes sensors.csv (every data line from the RP2040), events.csv and
  images.csv next to the photos, as a second copy of the sensor data. The
  third copy is the RP2040's own microSD card.
* Unified time: reads the Witty Pi 5 RTC over I2C, checks it against the Pi
  clock, and sends that time to the RP2040 every TIME_SYNC_S over the UART, so
  the SD-card log and the photos use the same clock.
* Low battery (INA238 alert on the RP2040): logged and stamped into the photos,
  recording continues.
* RP2040 watchdog: if no valid message arrives for RP2040_TIMEOUT_S while
  waiting on the pad, the Pi resets the RP2040 through an NPN transistor on
  its RST line (at most MAX_AUTO_RESETS times in AUTO_RESET_WINDOW_S). It
  never resets while recording. "--reset-rp2040" resets it once by hand.
  The transistor means a switched-off or failed Pi can never hold the RP2040
  in reset, so its backup battery keeps the sensor log running.

Wiring (Pi 40-pin header <-> RP2040 board screw terminal U3)
    Pi GPIO15 / RXD (pin 10)  <- U3 "TX>PI"   (RP2040 GPIO24)
    Pi GPIO14 / TXD (pin 8)   -> U3 "RX<PI"   (RP2040 GPIO25)
    Pi LAUNCH_GPIO            <- U3 "D13 OUT" (RP2040 GPIO13)   default BCM 17 = pin 11
    Pi RESET_GPIO -> 10 kOhm -> NPN base; NPN collector -> U3 "RST"; emitter -> GND
                                              (Feather reset)            default BCM 27 = pin 13
    Pi GND                    -- U3 "GND"
  The Witty Pi 5 uses only I2C (address 0x51), so GPIO14/15/17 are free.

One-time Pi setup
    sudo apt install -y python3-picamera2 python3-serial python3-smbus2 \
                        python3-gpiozero python3-lgpio python3-piexif
    sudo raspi-config -> Interface Options -> Serial Port:
        login shell over serial = No, serial port hardware = Yes
    add "dtparam=uart0=on" to /boot/firmware/config.txt, then reboot
    -> GPIO14/15 appear as /dev/ttyAMA0 on a Pi 5.
    Install the Witty Pi 5 software (wp5d) so the Pi clock is set from the RTC
    at boot. This script also checks the RTC itself and corrects for it.

Run
    python3 RaspberripiPhotos.py            # wait for launch
    python3 RaspberripiPhotos.py --test 10  # bench test: record 10 s now
"""

import argparse
import csv
import fcntl
import glob
import json
import os
import threading
import time
from concurrent.futures import ThreadPoolExecutor
from datetime import datetime

import piexif
import piexif.helper
import serial
from PIL import Image
from picamera2 import Picamera2

try:
    from smbus2 import SMBus
except ImportError:          # Clock check is skipped if smbus2 is missing.
    SMBus = None
try:
    from gpiozero import DigitalInputDevice, DigitalOutputDevice, InputDevice
except ImportError:          # Launch then relies on the UART message only; no RP2040 reset.
    DigitalInputDevice = DigitalOutputDevice = InputDevice = None

# --------------------------------------------------------------------------- settings
STORAGE_GLOB = "/media/*/*"          # External SSD mount point(s); first one found is used.
FALLBACK_DIR = os.path.expanduser("~/captures")
SERIAL_PORT = "/dev/ttyAMA0"         # GPIO14/15 UART on a Pi 5 (after dtparam=uart0=on).
PI_BAUD = 460800                     # Must match PI_BAUD in RP240SensorRead.ino.
LAUNCH_GPIO = 17                     # BCM number of the pin wired to RP2040 GPIO13.

# RP2040 reset. Flight wiring: an NPN transistor (2N2222 or similar) on the
# screw-terminal HAT - collector to U3 "RST", emitter to GND, base to
# RESET_GPIO through a 10 kOhm resistor. The pin is held LOW and driven HIGH
# for RESET_PULSE_S to reset the Feather. A switched-off or booting Pi leaves
# the transistor off, so it can never hold the RP2040 in reset.
# Set RESET_GPIO = None if the circuit is not fitted.
RESET_GPIO = 27                      # BCM 27 = physical pin 13 (boots with a pull-down = transistor off).
RESET_VIA_TRANSISTOR = True          # False only for a bench test with RST wired straight to the Pi pin.
AUTO_RESET = True                    # Reset the RP2040 if it goes silent while waiting on the pad.
RP2040_TIMEOUT_S = 10                # No valid message for this long = not responding (it sends every 0.5 s).
RESET_PULSE_S = 0.2                  # How long the RP2040 is held in reset.
RESET_BOOT_GRACE_S = 20              # After a reset, give it this long to boot before judging again.
MAX_AUTO_RESETS = 3                  # At most this many automatic resets ...
AUTO_RESET_WINDOW_S = 1800           # ... in this many seconds (stops a reset loop if it is truly dead).

RESOLUTION = (3840, 2160)            # 4K.
CAPTURE_HZ = 3.0                     # Photos per second while recording.
JPEG_QUALITY = 95
ENCODER_THREADS = 3                  # JPEG encoding runs in parallel with capture.
MAX_PENDING = 6                      # Frames waiting to be encoded before we skip one.

MAX_RECORD_S = 1200                  # Stop after 20 minutes no matter what.
STOP_AFTER_LANDED_S = 60             # Keep recording this long after LANDED.
TIME_SYNC_S = 5                      # Send the time to the RP2040 this often.
STATUS_S = 5                         # Console status line interval while waiting.

WITTYPI_BUS = 1
WITTYPI_ADDR = 0x51
WITTYPI_RTC_REG = 0x50               # sec, min, hour, weekday, day, month, year (BCD), local time.
WITTYPI_LOCK = "/var/lock/wittypi5_i2c.lock"   # Same lock file the wp5 software uses.
CLOCK_TOLERANCE_S = 2.0              # Pi clock vs RTC difference we accept without correcting.

# Fields of the RP2040 "$D" line, in order (see sendPiData() in the .ino).
D_FIELDS = [
    "epochMs", "state", "flags", "gTotal", "ax", "ay", "az", "gx", "gy", "gz",
    "qi", "qj", "qk", "qr", "yaw", "pitch", "roll", "hPa", "relAltM", "maxAltM",
    "tempC", "rh", "uvs", "als", "vbus", "amps", "lat", "lon", "gpsAltM", "sats", "maxG",
]
FLAG_NAMES = ["launched", "apogee", "landed", "lowBatt", "altReached", "bright",
              "freeFall", "shtAlert", "timeSynced"]


# --------------------------------------------------------------------------- unified clock
class UnifiedClock:
    """time.time() corrected to the Witty Pi 5 RTC.

    wp5d normally copies the RTC into the Pi clock at boot, so the correction
    is usually 0. If the Pi clock is off by more than CLOCK_TOLERANCE_S (wp5d
    not installed, or it failed), the RTC wins.
    """

    def __init__(self):
        self.offset_s = 0.0
        self.source = "pi-clock"
        self.rtc_diff_s = None

    def now(self):
        return time.time() + self.offset_s

    def now_ms(self):
        return int(round(self.now() * 1000))

    @staticmethod
    def _bcd(v):
        return (v >> 4) * 10 + (v & 0x0F)

    @staticmethod
    def _read_reg(bus, reg):
        """One register, read until two reads agree (same as wp5lib's i2c_get)."""
        last = None
        for _ in range(6):
            v = bus.read_byte_data(WITTYPI_ADDR, reg)
            if v == last:
                return v
            last = v
        raise RuntimeError(f"register 0x{reg:02X} unstable")

    def _read_rtc_once(self, bus):
        # One register at a time, like the vendor's get_rtc_time(); the Witty Pi
        # firmware is not guaranteed to auto-increment for a block read.
        r = [self._read_reg(bus, WITTYPI_RTC_REG + i) for i in range(7)]
        sec, mins, hour = self._bcd(r[0]), self._bcd(r[1]), self._bcd(r[2])
        day, month, year = self._bcd(r[4]), self._bcd(r[5]), 2000 + self._bcd(r[6])
        if not (year >= 2025 and 1 <= month <= 12 and 1 <= day <= 31 and hour <= 23
                and mins <= 59 and sec <= 59):
            raise RuntimeError(f"RTC value out of range: {r}")
        # The Witty Pi RTC holds LOCAL time; mktime converts local -> epoch.
        return time.mktime((year, month, day, hour, mins, sec, 0, 0, -1))

    def read_rtc(self):
        if SMBus is None:
            raise RuntimeError("smbus2 not installed")
        with open(WITTYPI_LOCK, "a+") as lock:
            fcntl.flock(lock, fcntl.LOCK_EX)      # Do not collide with wp5d on the bus.
            try:
                with SMBus(WITTYPI_BUS) as bus:
                    for _ in range(3):            # Read twice; retry if a second ticked over.
                        a = self._read_rtc_once(bus)
                        b = self._read_rtc_once(bus)
                        if abs(b - a) <= 1:
                            return b
            finally:
                fcntl.flock(lock, fcntl.LOCK_UN)
        raise RuntimeError("RTC reading unstable")

    def sync_from_wittypi(self):
        try:
            rtc = self.read_rtc()
        except Exception as err:                  # noqa: BLE001 - any failure: keep the Pi clock.
            print(f"[clock] Witty Pi RTC not read ({err}); using the Pi clock.")
            return
        # The RTC only counts whole seconds: compare at the middle of its second.
        diff = rtc + 0.5 - time.time()
        self.rtc_diff_s = diff
        if abs(diff) > CLOCK_TOLERANCE_S:
            self.offset_s = diff
            self.source = "wittypi-rtc"
            print(f"[clock] Pi clock is {diff:+.1f} s off the Witty Pi RTC: using RTC time.")
        else:
            self.source = "pi-clock(rtc-ok)"
            print(f"[clock] Pi clock matches the Witty Pi RTC ({diff:+.1f} s).")


# --------------------------------------------------------------------------- storage + logs
def find_storage():
    for path in sorted(glob.glob(STORAGE_GLOB)):
        if os.path.ismount(path) and os.access(path, os.W_OK):
            return path
    print("!" * 70)
    print(f"[storage] WARNING: no external SSD found under {STORAGE_GLOB}.")
    print(f"[storage] Photos will go to {FALLBACK_DIR} on the Pi's own SD card.")
    print("[storage] On a headless boot, mount the SSD in /etc/fstab and set STORAGE_GLOB.")
    print("!" * 70)
    os.makedirs(FALLBACK_DIR, exist_ok=True)
    return FALLBACK_DIR


class CsvLog:
    """Append-only CSV file, flushed at most once a second (thread-safe)."""

    def __init__(self, path, header):
        new = not os.path.exists(path)
        self.f = open(path, "a", newline="", buffering=1024 * 64)
        self.w = csv.writer(self.f)
        self.lock = threading.Lock()
        self.last_flush = 0.0
        if new:
            self.w.writerow(header)

    def write(self, row, flush=False):
        with self.lock:
            self.w.writerow(row)
            if flush or time.monotonic() - self.last_flush > 1.0:
                self.f.flush()
                os.fsync(self.f.fileno())
                self.last_flush = time.monotonic()

    def close(self):
        with self.lock:
            self.f.flush()
            os.fsync(self.f.fileno())
            self.f.close()


# --------------------------------------------------------------------------- RP2040 link
def nmea_checksum(body):
    cs = 0
    for ch in body.encode("ascii", "replace"):
        cs ^= ch
    return cs


class Rp2040Link(threading.Thread):
    """Reads $D / $E lines from the RP2040 and sends it the time."""

    def __init__(self, port, baud, clock, outdir):
        super().__init__(daemon=True)
        self.clock = clock
        self.ser = serial.Serial(port, baud, timeout=0.05)
        self.lock = threading.Lock()
        self.latest = None               # Newest $D data as a dict.
        self.latest_rx = 0.0             # time.monotonic() when it arrived.
        self.events = []                 # (unified ms, name, detail).
        self.launch_seen = threading.Event()
        self.landed_seen = threading.Event()
        self.abort_seen = threading.Event()
        self.low_batt = False
        self.bad_lines = 0
        self.last_valid_rx = time.monotonic()   # Any line with a good checksum; starts as "now" (grace at start).
        self.stop_flag = threading.Event()
        self.sensors_csv = CsvLog(os.path.join(outdir, "sensors.csv"),
                                  ["piUnifiedMs"] + D_FIELDS)
        self.events_csv = CsvLog(os.path.join(outdir, "events.csv"),
                                 ["piUnifiedMs", "rp2040EpochMs", "rp2040Ms", "event", "detail"])

    def send(self, body):
        line = f"${body}*{nmea_checksum(body):02X}\r\n"
        with self.lock:
            self.ser.write(line.encode("ascii"))

    def run(self):
        next_sync = 0.0
        buf = b""
        while not self.stop_flag.is_set():
            if time.monotonic() >= next_sync:     # Witty Pi RTC time -> RP2040.
                self.send(f"T,{self.clock.now_ms()}")
                next_sync = time.monotonic() + TIME_SYNC_S
            try:
                chunk = self.ser.read(512)
            except serial.SerialException as err:
                print(f"[link] serial error: {err}")
                time.sleep(0.5)
                continue
            if not chunk:
                continue
            buf += chunk
            while b"\n" in buf:
                raw, buf = buf.split(b"\n", 1)
                self._handle(raw.decode("ascii", "replace").strip())
            if len(buf) > 4096:                   # Garbage with no newline: drop it.
                buf = b""

    def _handle(self, line):
        if not line.startswith("$") or "*" not in line:
            return
        body, _, cs = line[1:].rpartition("*")
        try:
            if int(cs[:2], 16) != nmea_checksum(body):
                self.bad_lines += 1
                return
        except ValueError:
            self.bad_lines += 1
            return
        self.last_valid_rx = time.monotonic()     # The RP2040 is alive.
        parts = body.split(",")
        if parts[0] == "D" and len(parts) == 1 + len(D_FIELDS):
            data = {}
            try:
                for name, text in zip(D_FIELDS, parts[1:]):
                    if name == "state":
                        data[name] = text
                    elif name in ("epochMs", "flags", "sats"):
                        data[name] = int(float(text))
                    else:
                        data[name] = float(text)
            except ValueError:                    # A number did not parse: skip the line.
                self.bad_lines += 1
                return
            data["flagNames"] = [n for i, n in enumerate(FLAG_NAMES) if data["flags"] >> i & 1]
            with self.lock:
                self.latest = data
                self.latest_rx = time.monotonic()
            self.low_batt = bool(data["flags"] >> 3 & 1)
            self.sensors_csv.write([self.clock.now_ms()] + parts[1:])
        elif parts[0] == "E" and len(parts) >= 4:
            name = parts[3]
            detail = ",".join(parts[4:])
            now = self.clock.now_ms()
            with self.lock:
                self.events.append((now, name, detail))
            self.events_csv.write([now, parts[1], parts[2], name, detail], flush=True)
            print(f"[event] {name} {detail}")
            if name == "LAUNCH":
                self.abort_seen.clear()
                self.launch_seen.set()
            elif name == "ABORT":                 # False launch: RP2040 is back to waiting.
                self.launch_seen.clear()
                self.abort_seen.set()
            elif name == "LANDED":
                self.landed_seen.set()

    def seconds_silent(self):
        return time.monotonic() - self.last_valid_rx

    def log_pi_event(self, name, detail):
        """Record something the Pi did (e.g. a reset) in events.csv."""
        now = self.clock.now_ms()
        with self.lock:
            self.events.append((now, name, detail))
        self.events_csv.write([now, "", "", name, detail], flush=True)

    def snapshot(self):
        with self.lock:
            age = (time.monotonic() - self.latest_rx) * 1000 if self.latest else None
            data = dict(self.latest) if self.latest else None
            events = [e[1] for e in self.events]
        return data, age, events

    def close(self):
        self.stop_flag.set()
        self.join(timeout=1)
        self.ser.close()
        self.sensors_csv.close()
        self.events_csv.close()


# --------------------------------------------------------------------------- EXIF
def _rational(value, denom=1000):
    return (int(round(value * denom)), denom)


def _dms(deg):
    deg = abs(deg)
    d = int(deg)
    m = int((deg - d) * 60)
    s = (deg - d - m / 60) * 3600
    return ((d, 1), (m, 1), _rational(s, 1000))


def build_exif(cam_md, unified_ms, frame_no, data, age_ms, events, clock, camera_id):
    t = unified_ms / 1000.0
    local = datetime.fromtimestamp(t).astimezone()
    stamp = local.strftime("%Y:%m:%d %H:%M:%S")
    subsec = f"{unified_ms % 1000:03d}"
    offset = local.strftime("%z")
    offset = offset[:3] + ":" + offset[3:] if offset else "+00:00"

    summary = "no sensor data"
    if data:
        summary = (f"{data['state']} alt={data['relAltM']:.1f}m g={data['gTotal']:.2f} "
                   f"batt={data['vbus']:.2f}V T={data['tempC']:.1f}C")
    comment = {
        "frame": frame_no,
        "unifiedMs": unified_ms,
        "clockSource": clock.source,
        "rtcDiffS": None if clock.rtc_diff_s is None else round(clock.rtc_diff_s, 2),
        "sensorAgeMs": None if age_ms is None else round(age_ms),
        "events": events,
        "sensors": data,
    }

    zeroth = {
        piexif.ImageIFD.Make: "Raspberry Pi",
        piexif.ImageIFD.Model: str(camera_id),
        piexif.ImageIFD.Software: "Lightridge RaspberripiPhotos.py",
        piexif.ImageIFD.DateTime: stamp,
        piexif.ImageIFD.ImageDescription: summary,
    }
    exif = {
        piexif.ExifIFD.DateTimeOriginal: stamp,
        piexif.ExifIFD.DateTimeDigitized: stamp,
        piexif.ExifIFD.SubSecTimeOriginal: subsec,
        piexif.ExifIFD.SubSecTimeDigitized: subsec,
        piexif.ExifIFD.OffsetTimeOriginal: offset,
        piexif.ExifIFD.UserComment: piexif.helper.UserComment.dump(
            json.dumps(comment, separators=(",", ":")), encoding="ascii"),
    }
    if "ExposureTime" in cam_md:
        exif[piexif.ExifIFD.ExposureTime] = (int(cam_md["ExposureTime"]), 1000000)
    if "AnalogueGain" in cam_md:
        gain = cam_md["AnalogueGain"] * cam_md.get("DigitalGain", 1.0)
        exif[piexif.ExifIFD.ISOSpeedRatings] = int(gain * 100)

    gps = {}
    if data and data.get("sats", 0) > 0 and (data["lat"] != 0 or data["lon"] != 0):
        gps = {
            piexif.GPSIFD.GPSVersionID: (2, 3, 0, 0),
            piexif.GPSIFD.GPSLatitudeRef: "N" if data["lat"] >= 0 else "S",
            piexif.GPSIFD.GPSLatitude: _dms(data["lat"]),
            piexif.GPSIFD.GPSLongitudeRef: "E" if data["lon"] >= 0 else "W",
            piexif.GPSIFD.GPSLongitude: _dms(data["lon"]),
            piexif.GPSIFD.GPSAltitudeRef: 0 if data["gpsAltM"] >= 0 else 1,
            piexif.GPSIFD.GPSAltitude: _rational(abs(data["gpsAltM"]), 100),
            piexif.GPSIFD.GPSSatellites: str(data["sats"]),
        }
    return piexif.dump({"0th": zeroth, "Exif": exif, "GPS": gps})


# --------------------------------------------------------------------------- recorder
class Rp2040Reset:
    """Resets the RP2040 through its RST line.

    Transistor wiring (RESET_VIA_TRANSISTOR = True, the flight setup): the Pi
    pin drives the base of an NPN transistor whose collector is on RST. The pin
    is held LOW (transistor off, RP2040 runs) and driven HIGH only for the
    reset pulse. A switched-off or booting Pi leaves the transistor off.

    Direct wiring (RESET_VIA_TRANSISTOR = False, bench only): the Pi pin is a
    floating input and is driven LOW for the pulse; it is never driven HIGH.
    """

    def __init__(self, pin):
        self.pin = pin
        if RESET_VIA_TRANSISTOR:
            self.dev = DigitalOutputDevice(pin, initial_value=False)   # LOW = transistor off.
        else:
            self.dev = InputDevice(pin, pull_up=None, active_state=True)   # High impedance.
        self.recent = []                  # time.monotonic() of automatic resets.
        self.last_reset = None

    def pulse(self, seconds=RESET_PULSE_S):
        if RESET_VIA_TRANSISTOR:
            self.dev.on()                 # Base HIGH -> transistor pulls RST LOW = reset.
            try:
                time.sleep(seconds)
            finally:
                self.dev.off()            # Transistor off -> RP2040 restarts.
        else:
            self.dev.close()
            out = DigitalOutputDevice(self.pin, initial_value=False)    # Drive LOW = reset.
            try:
                time.sleep(seconds)
            finally:
                out.close()
                self.dev = InputDevice(self.pin, pull_up=None, active_state=True)  # Let go.
        self.last_reset = time.monotonic()

    def auto_reset_allowed(self):
        now = time.monotonic()
        self.recent = [t for t in self.recent if now - t < AUTO_RESET_WINDOW_S]
        return len(self.recent) < MAX_AUTO_RESETS

    def in_boot_grace(self):
        return self.last_reset is not None and time.monotonic() - self.last_reset < RESET_BOOT_GRACE_S

    def close(self):
        if RESET_VIA_TRANSISTOR:
            self.dev.off()
        self.dev.close()


def rp2040_needs_reset(link, resetter):
    """True when the RP2040 has been silent too long and an automatic reset is allowed."""
    if link is None or resetter is None or not AUTO_RESET:
        return False
    if resetter.in_boot_grace():
        return False
    return link.seconds_silent() >= RP2040_TIMEOUT_S and resetter.auto_reset_allowed()


class Recorder:
    def __init__(self, picam2, link, clock, outdir):
        self.picam2 = picam2
        self.link = link
        self.clock = clock
        self.outdir = outdir
        self.pool = ThreadPoolExecutor(max_workers=ENCODER_THREADS)
        self.pending = 0
        self.pending_lock = threading.Lock()
        self.frame_no = 0
        self.skipped = 0
        self.saved = 0
        self.images_csv = CsvLog(os.path.join(outdir, "images.csv"),
                                 ["file", "frame", "unifiedMs", "state", "relAltM", "gTotal",
                                  "vbus", "lowBatt", "sensorAgeMs"])

    def capture_one(self):
        with self.pending_lock:
            if self.pending >= MAX_PENDING:       # Encoder behind: skip rather than stall.
                self.skipped += 1
                return
            self.pending += 1
        unified_ms = self.clock.now_ms()
        request = self.picam2.capture_request()
        try:
            arr = request.make_array("main").copy()   # Copy so the buffer goes back to the camera.
            cam_md = request.get_metadata()
        finally:
            request.release()
        data, age, events = self.link.snapshot() if self.link else (None, None, [])
        self.frame_no += 1
        name = f"img_{self.frame_no:05d}_{unified_ms}.jpg"
        self.pool.submit(self._encode, name, arr, cam_md, unified_ms, self.frame_no, data, age, events)

    def _encode(self, name, arr, cam_md, unified_ms, frame_no, data, age, events):
        try:
            exif = build_exif(cam_md, unified_ms, frame_no, data, age, events, self.clock,
                              self.picam2.camera_properties.get("Model", "camera"))
            path = os.path.join(self.outdir, name)
            Image.fromarray(arr, "RGB").save(path, quality=JPEG_QUALITY, exif=exif)
            self.saved += 1
            self.images_csv.write([
                name, frame_no, unified_ms,
                data["state"] if data else "", data["relAltM"] if data else "",
                data["gTotal"] if data else "", data["vbus"] if data else "",
                int(self.link.low_batt) if self.link else "", "" if age is None else round(age),
            ])
        except Exception as err:                  # noqa: BLE001 - never let one frame stop the flight.
            print(f"[camera] frame {frame_no} failed: {err}")
        finally:
            with self.pending_lock:
                self.pending -= 1

    def close(self):
        self.pool.shutdown(wait=True)
        self.images_csv.close()


def setup_camera():
    picam2 = Picamera2()
    # BGR888 gives arrays in R,G,B order, which is what PIL expects.
    config = picam2.create_video_configuration(
        main={"format": "BGR888", "size": RESOLUTION},
        controls={"FrameRate": 10.0},
        buffer_count=4,
    )
    picam2.configure(config)
    picam2.start()
    time.sleep(2)                                 # Let exposure and white balance settle.
    return picam2


# --------------------------------------------------------------------------- main
def main():
    parser = argparse.ArgumentParser(description="Lightridge payload camera")
    parser.add_argument("--test", type=float, metavar="SECONDS",
                        help="start recording immediately for SECONDS (bench test)")
    parser.add_argument("--no-link", action="store_true",
                        help="run without the RP2040 UART (camera test only)")
    parser.add_argument("--reset-rp2040", action="store_true",
                        help="pulse the RP2040 reset line once and exit")
    args = parser.parse_args()

    if args.reset_rp2040:                     # Manual reset, then exit.
        if RESET_GPIO is None or InputDevice is None:
            print("[reset] RESET_GPIO is not set (or gpiozero is missing); nothing done.")
            return
        r = Rp2040Reset(RESET_GPIO)
        r.pulse()
        r.close()
        how = "HIGH (transistor)" if RESET_VIA_TRANSISTOR else "LOW (direct wire)"
        print(f"[reset] RP2040 reset: GPIO{RESET_GPIO} driven {how} for {RESET_PULSE_S} s.")
        return

    clock = UnifiedClock()
    clock.sync_from_wittypi()

    storage = find_storage()
    session = datetime.fromtimestamp(clock.now()).strftime("%Y%m%d_%H%M%S")
    outdir = os.path.join(storage, f"flight_{session}")
    os.makedirs(outdir, exist_ok=True)
    print(f"[storage] Saving to {outdir}")

    link = None
    if not args.no_link:
        link = Rp2040Link(SERIAL_PORT, PI_BAUD, clock, outdir)
        link.start()

    launch_pin = None
    if DigitalInputDevice is not None:
        # RP2040 GPIO13 drives this pin; the pull-down keeps it low if the wire is off.
        launch_pin = DigitalInputDevice(LAUNCH_GPIO, pull_up=False)

    resetter = None
    if RESET_GPIO is not None and InputDevice is not None and link is not None:
        resetter = Rp2040Reset(RESET_GPIO)

    picam2 = setup_camera()
    recorder = Recorder(picam2, link, clock, outdir)

    start_time = None
    landed_time = None
    stop_reason = None
    started_by_gpio = False
    pin_low_since = None
    interval = 1.0 / CAPTURE_HZ
    next_shot = 0.0
    next_status = 0.0
    if args.test:
        start_time = time.monotonic()
        print(f"[test] Recording for {args.test} s")

    try:
        print("[main] Waiting for launch (GPIO / UART). Ctrl+C to stop.")
        while True:
            now = time.monotonic()
            if start_time is None:
                if link is not None and link.abort_seen.is_set():
                    link.abort_seen.clear()       # Abort arrived while idle: nothing to stop.
                pin_high = launch_pin is not None and launch_pin.value == 1
                uart_launch = link is not None and link.launch_seen.is_set()
                if pin_high or uart_launch:
                    start_time = now
                    next_shot = now
                    started_by_gpio = pin_high
                    pin_low_since = None
                    how = "GPIO" if pin_high else "UART"
                    print(f"[main] LAUNCH ({how}) - recording at {CAPTURE_HZ} Hz")
                    if link:
                        link.send("R,1")
                elif rp2040_needs_reset(link, resetter):
                    # Waiting on the pad only: never reset during recording, because
                    # a reset drops GPIO13 and would look like an abort.
                    silent = link.seconds_silent()
                    print(f"[watchdog] RP2040 silent for {silent:.0f} s - pulling RST low")
                    resetter.recent.append(time.monotonic())
                    resetter.pulse()
                    link.log_pi_event("PI_RESET_RP2040", f"silent {silent:.0f}s")
                    if not resetter.auto_reset_allowed():
                        print(f"[watchdog] {MAX_AUTO_RESETS} resets in {AUTO_RESET_WINDOW_S // 60} min - "
                              "no more automatic resets; check the RP2040 board.")
                elif now >= next_status:
                    next_status = now + STATUS_S
                    data, age, _ = link.snapshot() if link else (None, None, [])
                    if data:
                        print(f"[wait] {data['state']} g={data['gTotal']:.2f} alt={data['relAltM']:.1f} "
                              f"batt={data['vbus']:.2f}V sats={data['sats']} age={age:.0f}ms")
                    else:
                        print("[wait] no data from the RP2040 yet")
                time.sleep(0.005)
                continue

            if now >= next_shot:                  # Fixed-rate capture.
                recorder.capture_one()
                next_shot += interval
                if next_shot < now:               # Fell behind: do not try to catch up.
                    next_shot = now + interval

            # False launch: the RP2040 sends ABORT and drops GPIO13. Either one
            # (GPIO must stay low 0.5 s) stops recording and goes back to waiting.
            # Photos already taken are kept.
            if launch_pin is not None and launch_pin.value == 0:
                pin_low_since = now if pin_low_since is None else pin_low_since
            else:
                pin_low_since = None
            gpio_abort = (started_by_gpio and pin_low_since is not None
                          and now - pin_low_since >= 0.5 and not args.test)
            if (link and link.abort_seen.is_set()) or gpio_abort:
                print(f"[main] ABORT ({'UART' if link and link.abort_seen.is_set() else 'GPIO low'}) - "
                      "false launch, back to waiting")
                if link:
                    link.abort_seen.clear()
                    link.launch_seen.clear()
                    link.send("R,0")
                start_time = None
                landed_time = None
                started_by_gpio = False
                continue

            if link and link.landed_seen.is_set() and landed_time is None:
                landed_time = now
            if args.test and now - start_time >= args.test:
                stop_reason = "test finished"
            elif now - start_time >= MAX_RECORD_S:
                stop_reason = "MAX_RECORD_S reached"
            elif landed_time is not None and now - landed_time >= STOP_AFTER_LANDED_S:
                stop_reason = "landed"
            if stop_reason:
                break
            time.sleep(0.002)
    except KeyboardInterrupt:
        stop_reason = "stopped by user"
    finally:
        print(f"[main] Stopping ({stop_reason}). Saved {recorder.saved} photos, "
              f"skipped {recorder.skipped}.")
        if link:
            try:
                link.send("R,0")
            except serial.SerialException:
                pass
        recorder.close()
        picam2.stop()
        if link:
            link.close()
        if launch_pin is not None:
            launch_pin.close()
        if resetter is not None:
            resetter.close()
        print("[main] Camera released, files closed.")


if __name__ == "__main__":
    main()
