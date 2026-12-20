# Lightridge HS SLI payload electronics

Flight code for the LHS_SLI_Rocketry sensor board. There are two parts:

- **RP240SensorRead.ino** runs on the Adafruit Feather RP2040 Adalogger. It
  reads all the sensors, detects launch, logs to microSD and shows data on the
  OLED.
- **RaspberripiPhotos.py** runs on the Raspberry Pi 5 with the Witty Pi 5
  HAT+. It takes 4K photos from launch and stores the sensor data in each
  photo's metadata.

See [CHANGELOG.md](CHANGELOG.md) for what changed in each version.

## How it works

```
LSM6DSO32 / BNO085 / LPS28DFW / SHT31 / LTR390 / INA238 / NEO-F10N GNSS
                         |
               Feather RP2040 Adalogger  ---- microSD log (backup copy)
                 |                |
       GPIO13 launch line    UART GPIO24/25 (data, events, time sync)
                 |                |
            Raspberry Pi 5 + Witty Pi 5 HAT+ (RTC) ---- 4K photos + CSV on SSD
```

1. On the pad, the RP2040 waits for launch: the 50 ms average of the total
   acceleration stays at or above 3 g for 200 ms.
2. On launch it sets GPIO13 HIGH and sends LAUNCH. The Pi starts taking photos
   at 3 per second.
3. If the barometer shows the rocket never climbed and the board is sitting
   still, the launch is cancelled. GPIO13 goes LOW, ABORT is sent, and both
   boards wait for launch again.
4. Every photo gets the newest sensor data in its EXIF. The RP2040 also logs
   everything to its own SD card, timestamped with the same clock (the Witty
   Pi RTC time, sent by the Pi).
5. After LANDED + 60 s, or 20 minutes at most, the Pi stops.

## Wiring (RP2040 board screw terminal U3 <-> Pi 40-pin header)

| U3 label | RP2040 pin | Pi pin |
|---|---|---|
| TX>PI | GPIO24 (UART1 TX) | GPIO15 / RXD (pin 10) |
| RX<PI | GPIO25 (UART1 RX) | GPIO14 / TXD (pin 8) |
| D13 OUT | GPIO13 launch line | `LAUNCH_GPIO`, default BCM 17 (pin 11) |
| GND | GND | GND |
| 5V | 5 V in from the Pi (through diode U1) | 5V |
| RST | Feather reset (RP2040 RUN pin) | Collector of an NPN transistor driven by `RESET_GPIO`, default BCM 27 (pin 13); see below |

The Witty Pi 5 uses only I2C (address 0x51), so these Pi pins are free.

**RP2040 reset from the Pi.** The Pi script restarts the RP2040 if it sends
nothing for 10 s while waiting on the pad. It never does this while
recording. Run `python3 RaspberripiPhotos.py --reset-rp2040` to reset it by
hand.

The reset goes through an NPN transistor (2N2222 or similar) mounted on the
screw-terminal HAT:

| Transistor pin | Connects to |
|---|---|
| Collector | U3 "RST" |
| Emitter | GND |
| Base | Pi GPIO27 (pin 13), through a 10 kΩ resistor |

The Pi holds the pin LOW (transistor off) and drives it HIGH for 0.2 s to
reset. A Pi that is switched off, booting or failed leaves the transistor
off, so it can never hold the RP2040 in reset. The RP2040 can therefore keep
logging on its backup battery. Set `RESET_GPIO = None` if the circuit is not
fitted. `RESET_VIA_TRANSISTOR = False` is only for a bench test with RST
wired straight to the Pi pin.

## RP2040 setup (Arduino IDE)

1. Boards Manager: install "Raspberry Pi Pico/RP2040" by Earle Philhower,
   then select **Adafruit Feather RP2040 Adalogger**.
2. Library Manager: install Adafruit SSD1306, Adafruit GFX, Adafruit LSM6DS,
   Adafruit BNO08x, Adafruit SHT31 Library, Adafruit LTR390 Library and
   SparkFun u-blox GNSS v3.
3. Open `RP240SensorRead.ino`. The IDE will offer to move it into a folder
   called `RP240SensorRead`; accept.
4. On the SparkFun GNSS board, cut the USB-TX and USB-RX jumpers so the UART
   pins work.
5. Fit only ONE of R3/R4 for the BNO085 address. Both together short 3V3 to
   GND.

Settings are at the top of the sketch: launch g and hold time, abort limits,
altitude event height, brightness level and low-battery voltage.

## Raspberry Pi 5 setup

```bash
sudo apt install -y python3-picamera2 python3-serial python3-smbus2 python3-gpiozero python3-lgpio python3-piexif
```

- `sudo raspi-config` -> Interface Options -> Serial Port: login shell = No,
  hardware = Yes.
- Add `dtparam=uart0=on` to `/boot/firmware/config.txt` and reboot. Check that
  `ls -l /dev/ttyAMA0` exists.
- Install the Witty Pi 5 software (`wp5d`) so the Pi clock is set from the RTC
  at boot.
- Mount the SSD at a fixed path in `/etc/fstab` if the Pi boots without a
  desktop, and set `STORAGE_GLOB`.
- Check that the Witty Pi's own low-voltage shutdown is set below 6.6 V (or
  disabled). Otherwise it can cut power before the low-battery warning.

Run:

```bash
python3 RaspberripiPhotos.py            # wait for launch
python3 RaspberripiPhotos.py --test 30  # bench test: record 30 s now
```

## Output files

- **RP2040 microSD:** `FLTnnn.CSV`, 55 columns with the unified time in the
  first column, plus `#EVENT` and `#SYNC` lines.
- **Pi SSD:** `flight_YYYYMMDD_HHMMSS/` holding:
  - `img_*.jpg` with sensor data in EXIF (the UserComment is JSON),
  - `sensors.csv` with every data line received,
  - `events.csv`,
  - `images.csv`.

## Bench checklist before flight

1. Compile and upload. On USB, check the startup register printout and the
   sensor list.
2. Connect the Pi. Data lines should start with a 13-digit time, and the OLED
   STATUS page should show `Clock RTC`.
3. Tap the board hard and drop it onto foam. GPIO13 must stay LOW.
4. Abort test: wait 5 s after power-on, spin the board for half a second,
   then set it still. GPIO13 should go HIGH, then LOW about 3 s later
   (`ABORT` in the log).
5. Run `--test 30` and check the skipped-photo count. Open one photo: red
   should look red.
6. Disconnect the Pi; the SD log must keep running.

## Legacy

`RP240SensorReads.py` is the earlier CircuitPython version of the sensor
code. It is not updated and is not used.
