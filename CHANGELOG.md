# Changelog

## v2.2.0 - 2026-12-20

### RaspberripiPhotos.py
- The RP2040 reset now goes through an NPN transistor on the screw-terminal
  HAT:
  - collector to U3 "RST",
  - emitter to GND,
  - base to GPIO27 through 10 kΩ.

  The Pi holds the pin LOW and drives it HIGH for the 0.2 s reset pulse
  (`RESET_VIA_TRANSISTOR = True`, the default).
- Why: with RST wired straight to the Pi, a switched-off or failed Pi could
  hold the RP2040 in reset through its GPIO protection diodes. The RP2040
  would then stop logging on its backup battery, which is exactly the failure
  the backup battery exists to cover. GPIO27 boots with a pull-down, so the
  transistor also stays off while the Pi boots.
- The direct-wire behaviour is kept as a bench option
  (`RESET_VIA_TRANSISTOR = False`).

### Verification
- Tested on a PC with simulated GPIO pins:
  - transistor mode: LOW idle, HIGH for 200 ms, back to LOW,
  - direct mode: float, LOW pulse, float, never HIGH,
  - the watchdog decisions and the full message/EXIF/RTC suite.
- Not tested on a real Pi 5 and transistor yet.

## v2.1.0 - 2026-12-06

### RaspberripiPhotos.py
- New RP2040 reset control on the U3 "RST" wire (`RESET_GPIO`, default
  BCM 27 / pin 13). The Pi pin is a floating input except during a 0.2 s
  LOW pulse; it is never driven HIGH.
- New watchdog. While waiting on the pad, if no valid message (correct
  checksum) arrives from the RP2040 for 10 s, the Pi resets it.
  - It then allows 20 s for the board to boot.
  - At most 3 automatic resets in 30 minutes, so a dead board isn't reset
    forever.
  - Each reset is logged as `PI_RESET_RP2040` in events.csv.
  - It never resets while recording, because a reset drops GPIO13, which
    would look like an abort.
- New `--reset-rp2040` option: reset the RP2040 once by hand and exit.
- Settings: `RESET_GPIO`, `AUTO_RESET`, `RP2040_TIMEOUT_S`, `RESET_PULSE_S`,
  `RESET_BOOT_GRACE_S`, `MAX_AUTO_RESETS`, `AUTO_RESET_WINDOW_S`.
- Known limitation: the wire is direct, so if the Pi is off while the RP2040
  is on, the dead Pi pin may hold the RP2040 in reset. Use a transistor for
  flight, or set `RESET_GPIO = None`.

### Verification
- Tested on a PC with simulated GPIO pins:
  - the pulse sequence (float, LOW for 200 ms, float),
  - every watchdog decision (talking, silent, boot grace, reset limit),
  - the liveness timer (refreshed only by lines with a good checksum).
- Not tested on a real Pi 5 yet.

## v2.0.0 - 2026-12-05

Rewrite of the RP2040 firmware and the Raspberry Pi camera script for the
LHS_SLI_Rocketry sensor board. Compared with v1 ("Initial commit").

### RP240SensorRead.ino (Feather RP2040 Adalogger)

**Launch detection and the Pi link**
- Launch is detected from acceleration only. GPIO13 goes HIGH and stays HIGH
  when the 50 ms average of the total acceleration stays at or above 3 g for
  200 ms (`LAUNCH_G`, `LAUNCH_HOLD_MS`, `LAUNCH_AVG_SAMPLES`). A LAUNCH message
  is also sent to the Pi on UART1 (GPIO24 TX, GPIO25 RX).
- The barometer is no longer used to detect launch, because a board powered
  while driving uphill would look like a launch.
- New false-launch abort. Between 2 s and 10 s after launch, if the barometer
  is working, the rocket has climbed less than 10 m, and the board sits still
  (0.8-1.2 g, rotating under 30 deg/s) for 1 s, the launch is cancelled.
  GPIO13 goes LOW, ABORT is sent to the Pi, and detection re-arms after 5 s.
  A failed barometer can only block an abort, never cause one.
- If the LSM6DSO32 fails (reads about 0 g for 1 s on the pad), the BNO085's
  accelerometer takes over launch detection.
- Flight states PAD, BOOST, COAST, DESCENT and LANDED, with events BURNOUT,
  FREEFALL, APOGEE and LANDED. Landing is also declared 15 minutes after
  launch.
- Streams sensor data (`$D`) to the Pi at 2 Hz on the pad and 10 Hz in
  flight, plus events (`$E`). All messages are NMEA-style with a checksum.
- Unified clock: the Pi sends Witty Pi RTC time (`$T`) every 5 s. GNSS time is
  the fallback until the Pi has sent it. Every log line carries the
  unified Unix time in ms.

**Sensor interrupt pins (all now used)**

| Sensor | Pin | Use |
|---|---|---|
| LSM6DSO32 INT1 | GPIO4 | Wake-up on take-off-sized acceleration (recorded with LAUNCH) |
| LSM6DSO32 INT2 | GPIO5 | Free fall, near apogee |
| BNO085 INT | GPIO6 | Data ready; the bus is only read when INT is low |
| INA238 ALERT | GPIO9 | 2S battery below 6.6 V for 2 s. Recording continues. The measured voltage is a backup if the ALERT pin fails |
| SHT31 ALERT | GPIO10 | Temperature/humidity alert, logged |
| LPS28DFW INT | GPIO11 | 100 m above the pad (`ALT` event) |
| LTR390 INT | GPIO12 | Brightness above `BRIGHT_ALS` (`BRIGHT` event) |

**Logging**
- Every reading is logged to the Adalogger microSD card (`FLTnnn.CSV`, 55
  columns, plus `#EVENT` and `#SYNC` lines). The second RP2040 core writes the
  card, so a slow card can't delay launch detection.
- Log rate is 5 Hz on the pad and 20 Hz in flight. The accelerometer is read
  at 100 Hz for launch detection.

**OLED**
- The five pages are kept. A STATUS page is added and shown throughout the
  flight: state, flight time, altitude, SD file, Pi link and clock source.

**Fixes**
- The GNSS is on the Feather's UART0 (TX/RX pins) on this board, not I2C. v1
  looked for it on I2C and could never find it. It now uses
  `SFE_UBLOX_GNSS_SERIAL` at 38400 baud.
- The Adafruit_LPS28 library writes the PHE/PLE/LIR interrupt bits one
  position too high (checked against ST datasheet DS13317). The firmware now
  writes that register directly.
- The SHT31 is read once a second with `readBoth()`. v1 made two blocking
  reads of about 20 ms each frame.
- The OLED no longer drops the whole I2C bus to 100 kHz after each refresh.
- 64-bit times are printed with a helper instead of `%lld`.

**Board options**
- BNO085 address: 0x4A or 0x4B is found automatically. Fit only ONE of R3/R4;
  fitting both shorts 3V3 to GND.
- Feather LiPo voltage on A3 is logged (R9/R10 divider).

### RaspberripiPhotos.py (Raspberry Pi 5)
- Waits for launch on the GPIO line (default BCM 17) or the UART LAUNCH
  message, whichever comes first. Then it saves 4K JPEGs at 3 Hz until LANDED
  + 60 s or 20 minutes at most.
- On ABORT (UART message, or GPIO13 low for 0.5 s) it stops recording, keeps
  the photos already taken, and waits for launch again.
- EXIF in every photo:
  - DateTimeOriginal and SubSecTimeOriginal on the unified clock,
  - GPS latitude, longitude, altitude and satellite count,
  - a UserComment JSON with every sensor value, the flight state and flags,
  - the camera's exposure and ISO.
- Writes `sensors.csv`, `events.csv` and `images.csv` next to the photos, as
  a second copy of the sensor data.
- Witty Pi 5 RTC: read over I2C (0x51), one register at a time and
  range-checked, like the vendor's software. It is used only if the Pi clock
  is more than 2 s off. The same lock file as `wp5d` is used.
- JPEG encoding runs in 3 threads so capture keeps its rate. Frames are
  skipped, not queued without limit, if encoding falls behind.
- Finds the external SSD under `/media/*/*` and warns loudly if it falls back
  to the Pi's own SD card.
- `--test SECONDS` bench mode, and `--no-link` for testing the camera alone.
- Fixes from v1: the invalid `quality=` argument to `capture_file`, and the
  hard-coded SSD path.

### Not changed
- `RP240SensorReads.py` (CircuitPython version of the sensor code) is NOT
  updated and is now out of date. Use `RP240SensorRead.ino`.

### Verification status
- The Pi script was tested on a PC with simulated RP2040 messages:
  - parsing, bad checksums, corrupt numbers,
  - LAUNCH, ABORT and re-launch,
  - EXIF read-back,
  - Witty Pi RTC read and range check.
- The launch and abort rules were simulated against an example SLI rocket
  (22.7 kg, L1520T-class, 12 ft rail) and the SLI minimum 5:1
  thrust-to-weight case:
  - launch at 0.26-0.27 s, still on the rail,
  - no abort in real flights, even with a frozen or sealed barometer,
  - false launches abort.
- Not yet done:
  - the firmware has not been compiled,
  - no interrupt has been tested on hardware,
  - camera colour order and 4K at 3 Hz throughput are unchecked.

  See the bench checklist in README.md.
