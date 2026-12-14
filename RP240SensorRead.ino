/*
  RP240SensorRead.ino  -  Lightridge HS SLI payload sensor board
  -------------------------------------------------------------------------
  Board : Adafruit Feather RP2040 Adalogger
  Core  : "Raspberry Pi Pico/RP2040" by Earle Philhower (arduino-pico),
          board "Adafruit Feather RP2040 Adalogger"
  Libraries (Library Manager):
          Adafruit SSD1306, Adafruit GFX, Adafruit LSM6DS, Adafruit BNO08x,
          Adafruit SHT31 Library, Adafruit LTR390 Library,
          SparkFun u-blox GNSS v3

  What this program does
  * Reads every sensor on the board and shows it on the OLED (5 pages as
    before, plus a STATUS page).
  * Logs every reading to the Adalogger's microSD card (backup copy of the
    flight data). The SD card is written by the second CPU core so a slow
    card can never delay launch detection.
  * Detects launch from acceleration only: the 50 ms average of the total
    acceleration must stay at or above LAUNCH_G (3 g) for LAUNCH_HOLD_MS
    (200 ms). The LSM6DSO32 INT1 pin also goes high on take-off-sized
    acceleration and is recorded with the event. If the LSM6DSO32 fails, the
    BNO085's accelerometer is used instead. The barometer is NOT used to
    detect launch. On launch:
      - GPIO13 goes HIGH and stays HIGH (wire to the Raspberry Pi 5),
      - a "LAUNCH" message is sent to the Pi over UART (GPIO24 TX, GPIO25 RX).
  * Streams sensor data to the Pi so it can put it into each photo's metadata.
  * Takes the time from the Pi (which gets it from the Witty Pi 5 RTC) so the
    SD log and the photos use the same clock. If the Pi has not sent the time
    yet, the GNSS time is used instead.
  * Uses the interrupt pin of every sensor that has one (see PIN MAP below).

  PIN MAP (from the LHS_SLI_Rocketry schematic)
    GPIO4  (D4)  <- LSM6DSO32 INT1 : launch-sized acceleration (active high)
    GPIO5  (D5)  <- LSM6DSO32 INT2 : free fall / coast near apogee (active high)
    GPIO6  (D6)  <- BNO085 INT     : "new data ready" (active low)
    GPIO9  (D9)  <- INA238 ALERT   : battery voltage too low (active low)
    GPIO10 (D10) <- SHT31 ALERT    : temperature/humidity alert (active high)
    GPIO11 (D11) <- LPS28DFW INT   : set height above the pad reached (active high)
    GPIO12 (D12) <- LTR390 INT     : brightness above set level (active low)
    GPIO13 (D13) -> launch signal to the Raspberry Pi (also lights the red LED)
    GPIO24 (D24) -> UART1 TX to the Pi RX      GPIO25 (D25) <- UART1 RX from the Pi TX
    GPIO0  (TX)  -> GNSS RX                    GPIO1  (RX)  <- GNSS TX   (UART0)
    GPIO26 (A0)  -- GNSS RESET (left alone)    GPIO27 (A1) -- GNSS EVENT (unused)
    GPIO28 (A2)  <- GNSS PPS (1 pulse per second once it has a fix)
    GPIO29 (A3)  <- Feather LiPo voltage through the 100k/100k divider (R9/R10)
    I2C (SDA/SCL): OLED 0x3C, LSM6DSO32 0x6A, BNO085 0x4A/0x4B, SHT31 0x44,
                   LTR390 0x53, LPS28DFW 0x5C, INA238 0x40

  MESSAGES TO/FROM THE PI (one line each, NMEA style "$...*CS")
    RP2040 -> Pi  $D,...   sensor data (2 Hz on the pad, 10 Hz in flight)
                  $E,...   event (BOOT, LAUNCH, BURNOUT, FREEFALL, APOGEE,
                           LANDED, ALT, BRIGHT, LOWBATT, LOWBATT_CLEAR, SHT)
                  $A,T,... acknowledgement of a time sync
    Pi -> RP2040  $T,<unix ms>   time sync (Witty Pi RTC time)
                  $R,<0|1>       Pi camera recording off/on (shown on OLED)
                  $Z             re-zero altitude (only while on the pad)
    CS = XOR of every character between '$' and '*', as 2 hex digits.
*/

#include <Wire.h>                    // I2C bus.
#include <SPI.h>                     // SPI bus (used by the SD card).
#include <SD.h>                      // microSD card files.
#include <pico/util/queue.h>         // Safe hand-off of log lines from core 0 to core 1.
#include <Adafruit_GFX.h>            // Drawing library the display driver needs.
#include <Adafruit_SSD1306.h>        // 0.96" OLED driver.
#include <Adafruit_LSM6DSO32.h>      // Accelerometer + gyroscope.
#include <Adafruit_BNO08x.h>         // Orientation sensor.
#include <Adafruit_SHT31.h>          // Temperature/humidity sensor.
#include <Adafruit_LTR390.h>         // UV/light sensor.
#include <SparkFun_u-blox_GNSS_v3.h> // NEO-F10N GPS.

// ===========================================================================
// SETTINGS - change these for your flight
// ===========================================================================
// Launch detection: acceleration ONLY (no barometer - a car driving uphill
// would look like a launch to it). GPIO13 goes HIGH when the 50 ms average
// of the total acceleration stays at or above LAUNCH_G for LAUNCH_HOLD_MS.
// Example SLI rocket (22.7 kg, L1520T-class, 12 ft rail): the accelerometer
// reads 6.7-8 g during the burn (5 g at the SLI minimum 5:1 thrust-to-weight),
// so 3 g / 200 ms triggers 0.26 s after ignition, 1.2-1.6 m up the rail.
// Drops, bumps and potholes last under 60 ms, so they cannot reach 200 ms.
const float LAUNCH_INT_G       = 3.0;   // LSM6DSO32 INT1 goes high when any axis passes this (g, 0.5 g steps).
const float LAUNCH_G           = 3.0;   // Average total acceleration that counts as "motor burning" (g).
const uint32_t LAUNCH_HOLD_MS  = 200;   // ...and it must stay there this long (ms).
const int LAUNCH_AVG_SAMPLES   = 5;     // Average over 5 readings x 10 ms = 50 ms (smooths motor vibration).
const uint32_t ARM_DELAY_MS    = 5000;  // No launch detection for this long after power-on (sensors settling).
const uint32_t LSM_DEAD_MS     = 1000;  // LSM6DSO32 reading ~0 g this long on the pad = failed -> use the BNO085's accelerometer.

// False-launch abort. After a LAUNCH, if ALL of these are true the launch is
// cancelled: GPIO13 goes LOW again, the Pi stops recording and both re-arm.
//   1. between ABORT_FROM_MS and ABORT_UNTIL_MS after the launch was declared,
//   2. the barometer is working (reading valid and still changing),
//   3. the rocket has NOT climbed ABORT_MAX_RISE_M since the launch,
//   4. the accelerometer says it is sitting still (0.8-1.2 g, little rotation)
//      for ABORT_STILL_MS.
// A real flight can never pass test 3: the example SLI rocket is 85-125 m up
// 2 s after ignition, and once it climbs past 10 m no abort is possible.
// If the barometer has failed, test 2 fails and the launch is never aborted.
const uint32_t ABORT_FROM_MS    = 2000;
const uint32_t ABORT_UNTIL_MS   = 10000;
const float ABORT_MAX_RISE_M    = 10.0;
const uint32_t ABORT_STILL_MS   = 1000;
const float ABORT_STILL_DPS     = 30.0;  // Rotation rate below this counts as still.
const uint32_t BARO_FROZEN_MS   = 1000;  // Pressure reading unchanged this long = barometer not working.
const float BURNOUT_G          = 1.5;   // After launch, total g below this ...
const uint32_t BURNOUT_MS      = 200;   // ... for this long = motor burnout.
const float APOGEE_DROP_M      = 5.0;   // Apogee = altitude has dropped this far below the highest point (m).
const float LANDED_BAND_M      = 3.0;   // Landed = altitude stays within +/- this (m) ...
const uint32_t LANDED_STILL_MS = 20000; // ... for this long (ms) after apogee.
const uint32_t LANDED_TIMEOUT_MS = 900000; // Declare landed anyway 15 min after launch.

// Interrupt thresholds written into the sensors
const float ALT_EVENT_M        = 100.0; // LPS28DFW INT goes high this far above the pad (m).
const uint32_t BRIGHT_ALS      = 5000;  // LTR390 INT goes low when the light count passes this (raw count, gain 3, 18-bit).
const float LOW_BATT_V         = 6.6;   // INA238 ALERT when the 2S battery falls below this (V). 3.3 V per cell.
const uint32_t LOW_BATT_HOLD_MS = 2000; // ALERT must stay on this long before LOWBATT is reported (ignores load spikes).
const float LOW_BATT_CLEAR_V   = 6.8;   // LOWBATT clears when the battery recovers above this (V).
const uint8_t FREEFALL_DUR_SAMPLES = 20;// LSM6DSO32 INT2: below 312 mg on all axes for this many samples (20 x 4.8 ms = 96 ms).

// Hardware
const float SHUNT_OHMS     = 0.015;  // INA238 breakout shunt resistor (Adafruit 6349: 15 mOhm).
const uint32_t I2C_HZ      = 400000; // I2C speed. Drop to 100000 if the bus gives errors.
const uint32_t PI_BAUD     = 460800; // UART speed to the Pi. Must match PI_BAUD in RaspberripiPhotos.py.
const uint32_t GNSS_BAUD   = 38400;  // NEO-F10N UART1 factory default.

// Timing
const uint32_t FAST_MS        = 10;   // Accelerometer read rate for launch detection (100 Hz).
const uint32_t FRAME_PAD_MS   = 200;  // Full sensor frame on the pad (5 Hz).
const uint32_t FRAME_FLIGHT_MS = 50;  // Full sensor frame in flight (20 Hz).
const uint32_t PI_PAD_MS      = 500;  // $D data to the Pi on the pad (2 Hz).
const uint32_t PI_FLIGHT_MS   = 100;  // $D data to the Pi in flight (10 Hz).
const uint32_t OLED_PAD_MS    = 250;  // OLED refresh on the pad.
const uint32_t OLED_FLIGHT_MS = 1000; // OLED refresh in flight (saves I2C time).
const uint32_t SHT_MS         = 1000; // SHT31 read interval (each read blocks about 20 ms).
const uint32_t PAGE_MS        = 3000; // OLED page change.
const int NUM_PAGES           = 6;

// ===========================================================================
// PINS AND ADDRESSES
// ===========================================================================
#define PIN_LSM_INT1   4
#define PIN_LSM_INT2   5
#define PIN_BNO_INT    6
#define PIN_INA_ALERT  9
#define PIN_SHT_ALERT  10
#define PIN_LPS_INT    11
#define PIN_LTR_INT    12
#define PIN_LAUNCH_OUT 13
#define PIN_PI_TX      24
#define PIN_PI_RX      25
#define PIN_GNSS_TX    0
#define PIN_GNSS_RX    1
#define PIN_GNSS_PPS   28
#define PIN_VBAT       29

#define LSM_ADDR 0x6A
#define LPS_ADDR 0x5C
#define INA_ADDR 0x40
#define SHT_ADDR 0x44
#define SCREEN_W 128
#define SCREEN_H 64
#define RAD2DEG  57.29578
#define GRAVITY  9.80665

#define SerialPi   Serial2   // UART1 on GPIO24/25.
#define SerialGNSS Serial1   // UART0 on GPIO0/1.

// LSM6DSO32 registers (DocID032891 Rev 1, section 9)
#define LSM_TAP_CFG0    0x56  // b0 LIR, b4 SLOPE_FDS
#define LSM_TAP_CFG2    0x58  // b7 INTERRUPTS_ENABLE
#define LSM_WAKE_THS    0x5B  // b6 USR_OFF_ON_WU, b5..0 WK_THS
#define LSM_WAKE_DUR    0x5C  // b7 FF_DUR5, b6..5 WAKE_DUR, b4 WAKE_THS_W
#define LSM_FREE_FALL   0x5D  // b7..3 FF_DUR[4:0], b2..0 FF_THS
#define LSM_MD1_CFG     0x5E  // b5 INT1_WU
#define LSM_MD2_CFG     0x5F  // b4 INT2_FF
#define LSM_ALL_INT_SRC 0x1A
#define LSM_WAKE_SRC    0x1B  // b3 WU_IA, b5 FF_IA

// LPS28DFW registers (DS13317 Rev 1, section 9). NOTE: the Adafruit_LPS28
// library puts PHE/PLE/LIR one bit too high, so we write these directly.
#define LPS_INT_CFG   0x0B  // b0 PHE, b1 PLE, b2 LIR, b6 RESET_ARP, b7 AUTOREFP
#define LPS_THS_P_L   0x0C  // threshold = hPa x 16 (1260 hPa mode)
#define LPS_THS_P_H   0x0D
#define LPS_CTRL1     0x10  // b6..3 ODR, b2..0 AVG
#define LPS_CTRL2     0x11  // b3 BDU
#define LPS_CTRL3     0x12  // b3 INT_H_L, b1 PP_OD, b0 IF_ADD_INC
#define LPS_CTRL4     0x13  // b4 INT_EN
#define LPS_INT_SRC   0x24  // b0 PH, b1 PL, b2 IA
#define LPS_PRESS_OUT 0x28

// INA238 registers (SLYS025B)
#define INA_ADC_CONFIG 0x01 // MODE | VBUSCT | VSHCT | VTCT | AVG
#define INA_VSHUNT     0x04
#define INA_VBUS       0x05
#define INA_DIAG_ALRT  0x0B // b13 SLOWALERT, b12 APOL, b3 BUSUL
#define INA_BUVL       0x0F // bus under-voltage limit, 3.125 mV/LSB

// ===========================================================================
// OBJECTS AND STATE
// ===========================================================================
// Last two numbers: I2C speed during and after a display update. Without them
// the library drops the whole bus back to 100 kHz after every refresh.
Adafruit_SSD1306 oled(SCREEN_W, SCREEN_H, &Wire, -1, I2C_HZ, I2C_HZ);
Adafruit_LSM6DSO32 lsm;
Adafruit_BNO08x bno(-1);               // No reset pin is wired.
Adafruit_SHT31 sht(&Wire);
Adafruit_LTR390 ltr;
SFE_UBLOX_GNSS_SERIAL gnss;            // GNSS is on UART0 on this board.
sh2_SensorValue_t bnoVal;

bool oledOk, lsmOk, bnoOk, shtOk, ltrOk, gnssOk, lpsOk, inaOk;
uint8_t bnoAddr = 0;

// Latest readings
float qi, qj, qk, qr = 1;
float linX, linY, linZ, gravX, gravY, gravZ, magX, magY, magZ;
float accX, accY, accZ, gyrX, gyrY, gyrZ;
float hpa, tempC, rh, uvs, als, vbus, amps, feathV;
float lat, lon, gpsAlt;
int sats;
float gTotal, gyroDps, relAlt, groundHpa, maxAlt, maxG, maxGyro, energyWh;
float yaw, pitch, roll, dewC, watts, heading, magTotal;

// Flight state
enum FlightState { PAD, BOOST, COAST, DESCENT, LANDED };
const char* STATE_NAMES[] = {"PAD", "BOOST", "COAST", "DESCENT", "LANDED"};
FlightState state = PAD;
uint32_t launchMs = 0, highGSinceMs = 0, lowGSinceMs = 0, lsmZeroSinceMs = 0;
bool lsmDead = false;                // Set if the LSM6DSO32 stops giving real readings.
uint32_t armAtMs = 0;                // Launch detection starts at this millis() (power-on or after an abort).
float altAtLaunch = 0, maxRiseSinceLaunch = 0;
uint32_t stillSinceMs = 0;           // Start of the current "sitting still" stretch, 0 = moving.
float lastHpa = 0;
uint32_t lastHpaChangeMs = 0;        // Last time the pressure reading changed (barometer alive).
float gAvg50 = 1.0;                  // Latest 50 ms average of total g.
float gWindow[LAUNCH_AVG_SAMPLES];   // Last 5 readings for the 50 ms average.
int gWindowPos = 0, gWindowCount = 0;
uint32_t landedWindowMs = 0;
float landedWindowAlt = 0;
bool apogeeSeen = false, freeFallSeen = false;

// Interrupt flags (set inside the interrupt handlers, cleared in loop)
volatile bool lsmInt1Flag = false, lsmInt2Flag = false, lpsIntFlag = false;
volatile bool ltrIntFlag = false, inaIntFlag = false, shtIntFlag = false;
volatile uint32_t ppsMs = 0;
volatile uint32_t ppsCount = 0;

// Event latches
bool altReached = false, brightSeen = false, lowBatt = false, shtAlertSeen = false;
uint32_t inaLowSinceMs = 0, inaHighSinceMs = 0;

// Time (unified clock)
int64_t epochOffsetMs = 0;   // unix time in ms = millis() + epochOffsetMs
uint8_t timeSrc = 0;         // 0 = none, 1 = Pi/Witty Pi RTC, 2 = GNSS
uint32_t lastPiMsgMs = 0;
bool piRecording = false;

// SD card (run by core 1)
#define LOG_LINE_MAX 512
struct LogLine { char s[LOG_LINE_MAX]; bool flushNow; };
queue_t logQueue;
volatile bool core0Ready = false, sdReady = false, sdFailed = false;
volatile uint32_t sdRows = 0, sdDrops = 0;
char sdName[16] = "-";
File logFile;

const char CSV_HEADER[] =
  "epochMs,ms,state,ax,ay,az,gx,gy,gz,qi,qj,qk,qr,hPa,tempC,rh,uvs,vbus,amps,"
  "lat,lon,altM,sats,yaw,pitch,roll,gTotal,relAltM,linX,linY,linZ,magX,magY,magZ,"
  "headingDeg,als,dewC,watts,energyWh,maxG,maxGyroDps,flightS,freeFall,feathV,"
  "pinLsm1,pinLsm2,pinBno,pinIna,pinSht,pinLps,pinLtr,lowBatt,altReached,bright,timeSrc";

// ===========================================================================
// SMALL HELPERS
// ===========================================================================
uint8_t rd8(uint8_t addr, uint8_t reg) {          // Read one register byte.
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.endTransmission(false);
  Wire.requestFrom(addr, (uint8_t)1);
  return Wire.read();
}

void wr8(uint8_t addr, uint8_t reg, uint8_t v) {  // Write one register byte.
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.write(v);
  Wire.endTransmission();
}

int16_t rd16be(uint8_t addr, uint8_t reg) {       // Read a big-endian 16-bit register (INA238).
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.endTransmission(false);
  Wire.requestFrom(addr, (uint8_t)2);
  int16_t hi = Wire.read();
  return (hi << 8) | Wire.read();
}

void wr16be(uint8_t addr, uint8_t reg, uint16_t v) { // Write a big-endian 16-bit register (INA238).
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.write(v >> 8);
  Wire.write(v & 0xFF);
  Wire.endTransmission();
}

bool i2cPresent(uint8_t addr) {
  Wire.beginTransmission(addr);
  return Wire.endTransmission() == 0;
}

float readPressureHpa() {                         // LPS28DFW pressure, 1/4096 hPa per count.
  Wire.beginTransmission(LPS_ADDR);
  Wire.write(LPS_PRESS_OUT);
  Wire.endTransmission(false);
  Wire.requestFrom((uint8_t)LPS_ADDR, (uint8_t)3);
  int32_t p = Wire.read();
  p |= (int32_t)Wire.read() << 8;
  p |= (int32_t)Wire.read() << 16;
  if (p & 0x800000) p |= 0xFF000000;
  return p / 4096.0;
}

// Pressure difference (hPa) between the pad and a height h metres above it.
float hpaDropForHeight(float padHpa, float h) {
  return padHpa - padHpa * pow(1.0 - h / 44330.0, 5.255);
}

// Days since 1970-01-01 for a calendar date (Howard Hinnant's algorithm).
int64_t daysFromCivil(int y, unsigned m, unsigned d) {
  y -= m <= 2;
  const int era = (y >= 0 ? y : y - 399) / 400;
  const unsigned yoe = (unsigned)(y - era * 400);
  const unsigned doy = (153 * (m > 2 ? m - 3 : m + 9) + 2) / 5 + d - 1;
  const unsigned doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
  return (int64_t)era * 146097 + (int64_t)doe - 719468;
}

int64_t nowEpochMs() {                            // Unified time, 0 until a clock source is known.
  return timeSrc ? (int64_t)millis() + epochOffsetMs : 0;
}

// Writes a 64-bit number as text into out (at least 21 bytes) and returns out.
// Used instead of printf's "%lld", which some small C libraries do not support.
const char* i64str(int64_t v, char* out) {
  char tmp[21];
  int n = 0;
  bool neg = v < 0;
  uint64_t u = neg ? (uint64_t)(-(v + 1)) + 1 : (uint64_t)v;
  do { tmp[n++] = '0' + (u % 10); u /= 10; } while (u);
  int k = 0;
  if (neg) out[k++] = '-';
  while (n) out[k++] = tmp[--n];
  out[k] = 0;
  return out;
}

// ===========================================================================
// SD LOG QUEUE (core 0 adds lines, core 1 writes them)
// ===========================================================================
void sdQueue(const char* text, bool flushNow) {
  if (sdFailed) return;
  LogLine item;
  strncpy(item.s, text, LOG_LINE_MAX - 1);
  item.s[LOG_LINE_MAX - 1] = 0;
  item.flushNow = flushNow;
  if (!queue_try_add(&logQueue, &item)) sdDrops++; // Card too slow: count it, never wait.
}

// ===========================================================================
// PI LINK
// ===========================================================================
void piSend(const char* body) {                   // Adds "$", checksum and newline.
  uint8_t cs = 0;
  for (const char* c = body; *c; c++) cs ^= (uint8_t)*c;
  char tail[8];
  snprintf(tail, sizeof(tail), "*%02X\r\n", cs);
  SerialPi.write('$');
  SerialPi.write(body);
  SerialPi.write(tail);
}

void logEvent(const char* name, const char* detail) {
  char t[24];
  i64str(nowEpochMs(), t);
  char body[200];
  snprintf(body, sizeof(body), "E,%s,%lu,%s,%s", t, (unsigned long)millis(), name, detail);
  piSend(body);
  char line[220];
  snprintf(line, sizeof(line), "#EVENT,%s,%lu,%s,%s", t, (unsigned long)millis(), name, detail);
  sdQueue(line, true);
  if (Serial) Serial.println(line);
}

void setEpochFrom(int64_t unixMs, uint8_t src) {
  int64_t newOffset = unixMs - (int64_t)millis();
  char t[24], step[24];
  i64str(unixMs, t);
  i64str(timeSrc ? newOffset - epochOffsetMs : 0, step);
  char line[120];
  snprintf(line, sizeof(line), "#SYNC,%s,%lu,src=%u,stepMs=%s", t, (unsigned long)millis(), src, step);
  epochOffsetMs = newOffset;
  timeSrc = src;
  sdQueue(line, true);
}

void lpsRearm();                                  // Defined further down.

void handlePiLine(char* line) {                   // line = text between '$' and '*'.
  if (line[0] == 'T' && line[1] == ',') {         // Time sync from the Pi (Witty Pi RTC).
    int64_t t = strtoll(line + 2, nullptr, 10);
    if (t > 1600000000000LL) {                    // Sanity check: after Sept 2020.
      setEpochFrom(t, 1);
      char ack[64], t[24];
      snprintf(ack, sizeof(ack), "A,T,%s", i64str(nowEpochMs(), t));
      piSend(ack);
    }
  } else if (line[0] == 'R' && line[1] == ',') {  // Pi camera recording status.
    piRecording = line[2] == '1';
  } else if (line[0] == 'Z' && state == PAD) {    // Re-zero altitude on the pad.
    groundHpa = 0;
    maxAlt = 0;
    altReached = false;
    lpsRearm();
    logEvent("REZERO", "pad");
  }
}

void pollPi() {                                   // Read "$...*CS" lines from the Pi.
  static char buf[96];
  static uint8_t len = 0;
  while (SerialPi.available()) {
    char c = SerialPi.read();
    if (c == '$') { len = 0; continue; }
    if (c == '\r' || c == '\n') { len = 0; continue; }
    if (c == '*') {                               // End of body: check the 2 checksum digits.
      buf[len] = 0;
      uint32_t t0 = millis();
      while (SerialPi.available() < 2 && millis() - t0 < 5) {}
      if (SerialPi.available() < 2) { len = 0; continue; }
      char h[3] = {(char)SerialPi.read(), (char)SerialPi.read(), 0};
      uint8_t cs = 0;
      for (uint8_t i = 0; i < len; i++) cs ^= (uint8_t)buf[i];
      if (strtoul(h, nullptr, 16) == cs) {
        lastPiMsgMs = millis();
        handlePiLine(buf);
      }
      len = 0;
      continue;
    }
    if (len < sizeof(buf) - 1) buf[len++] = c;
  }
}

// ===========================================================================
// INTERRUPT HANDLERS (keep them tiny: just set a flag)
// ===========================================================================
void isrLsm1() { lsmInt1Flag = true; }
void isrLsm2() { lsmInt2Flag = true; }
void isrLps()  { lpsIntFlag = true; }
void isrLtr()  { ltrIntFlag = true; }
void isrIna()  { inaIntFlag = true; }
void isrSht()  { shtIntFlag = true; }
void isrPps()  { ppsMs = millis(); ppsCount++; }

// ===========================================================================
// SENSOR SET-UP
// ===========================================================================
void report(const char* name, bool ok) {
  Serial.print(name);
  Serial.println(ok ? " ok" : " FAIL");
  if (!oledOk) return;
  oled.print(name);
  oled.println(ok ? " ok" : " FAIL");
  oled.display();
}

void setupLsm() {
  lsmOk = lsm.begin_I2C(LSM_ADDR, &Wire);
  if (!lsmOk) return;
  lsm.setAccelRange(LSM6DSO32_ACCEL_RANGE_32_G);  // Rocket boost can pass 16 g.
  lsm.setAccelDataRate(LSM6DS_RATE_208_HZ);
  lsm.setGyroRange(LSM6DS_GYRO_RANGE_2000_DPS);
  lsm.setGyroDataRate(LSM6DS_RATE_208_HZ);

  // INT1 = wake-up on high acceleration. USR_OFF_ON_WU=1 feeds the plain
  // (low-pass, not high-pass) acceleration to the wake-up comparator, so a
  // sustained boost keeps it high. Any axis above WK_THS triggers.
  // 1 LSB = full scale / 64 = 32 g / 64 = 0.5 g.
  int ths = (int)(LAUNCH_INT_G / 0.5 + 0.5);
  ths = constrain(ths, 1, 63);
  wr8(LSM_ADDR, LSM_WAKE_THS, 0x40 | ths);
  // WAKE_DUR = 3 samples (about 14 ms at 208 Hz), WAKE_THS_W = 0 (FS/64), FF_DUR5 = 0.
  wr8(LSM_ADDR, LSM_WAKE_DUR, 3 << 5);
  // INT2 = free fall: all axes below 312 mg (FF_THS=000) for FREEFALL_DUR_SAMPLES samples.
  wr8(LSM_ADDR, LSM_FREE_FALL, (uint8_t)((FREEFALL_DUR_SAMPLES & 0x1F) << 3));
  // SLOPE_FDS=1 selects the filter branch that USR_OFF_ON_WU switches to plain
  // low-pass data (with SLOPE_FDS=0 the slope filter would ignore a steady boost).
  // LIR=0: the pin follows the condition (not latched).
  wr8(LSM_ADDR, LSM_TAP_CFG0, 0x10);
  wr8(LSM_ADDR, LSM_MD1_CFG, 0x20);               // INT1_WU.
  wr8(LSM_ADDR, LSM_MD2_CFG, 0x10);               // INT2_FF.
  wr8(LSM_ADDR, LSM_TAP_CFG2, 0x80);              // INTERRUPTS_ENABLE.
  // INT pins stay at their power-on default: active high, push-pull.
  Serial.printf("LSM6DSO32 regs: WAKE_THS=%02X WAKE_DUR=%02X FF=%02X MD1=%02X MD2=%02X TAP2=%02X\n",
                rd8(LSM_ADDR, LSM_WAKE_THS), rd8(LSM_ADDR, LSM_WAKE_DUR),
                rd8(LSM_ADDR, LSM_FREE_FALL), rd8(LSM_ADDR, LSM_MD1_CFG),
                rd8(LSM_ADDR, LSM_MD2_CFG), rd8(LSM_ADDR, LSM_TAP_CFG2));
}

void enableBnoReports() {
  bno.enableReport(SH2_ROTATION_VECTOR, 20000);     // 50 Hz orientation.
  bno.enableReport(SH2_LINEAR_ACCELERATION, 20000); // 50 Hz acceleration without gravity.
  bno.enableReport(SH2_GRAVITY, 20000);             // 50 Hz gravity direction.
}

void setupBno() {
  // R3 fitted -> address 0x4B, R4 fitted -> 0x4A. Fit only ONE of them.
  const uint8_t addrs[] = {0x4A, 0x4B};
  for (uint8_t a : addrs) {
    if (i2cPresent(a) && bno.begin_I2C(a, &Wire)) { bnoAddr = a; bnoOk = true; break; }
  }
  if (bnoOk) enableBnoReports();
}

void setupLps() {
  lpsOk = rd8(LPS_ADDR, 0x0F) == 0xB4;            // WHO_AM_I.
  if (!lpsOk) return;
  wr8(LPS_ADDR, LPS_CTRL2, 0x08);                 // BDU: high and low bytes from the same sample.
  wr8(LPS_ADDR, LPS_CTRL1, (0b0100 << 3) | 0b010);// 25 Hz, 16-sample average.
  wr8(LPS_ADDR, LPS_CTRL3, 0x01);                 // INT active high, push-pull, address auto-increment.
}

// (Re)capture the pad pressure as the LPS28DFW reference and arm the
// "height reached" interrupt. Called once groundHpa is known, and on $Z.
void lpsRearm() {
  if (!lpsOk) return;
  wr8(LPS_ADDR, LPS_CTRL4, 0x00);                 // INT pin off while we change settings.
  wr8(LPS_ADDR, LPS_INT_CFG, 0x40);               // RESET_ARP: forget the old reference.
  if (groundHpa <= 0) return;                     // Armed later, once the pad pressure is known.
  uint32_t ths = (uint32_t)(hpaDropForHeight(groundHpa, ALT_EVENT_M) * 16.0 + 0.5);
  if (ths > 0x7FFF) ths = 0x7FFF;
  wr8(LPS_ADDR, LPS_THS_P_L, ths & 0xFF);
  wr8(LPS_ADDR, LPS_THS_P_H, (ths >> 8) & 0x7F);
  wr8(LPS_ADDR, LPS_INT_CFG, 0x80 | 0x02);        // AUTOREFP (next sample = reference) + PLE (pressure low = higher up).
  rd8(LPS_ADDR, LPS_INT_SRC);                     // Clear any old flag.
  wr8(LPS_ADDR, LPS_CTRL4, 0x10);                 // INT_EN: interrupt signal on the INT pin.
  Serial.printf("LPS28DFW armed: pad %.2f hPa, %0.0f m = %.2f hPa drop (THS=%lu)\n",
                groundHpa, ALT_EVENT_M, ths / 16.0, (unsigned long)ths);
}

void setupLtr() {
  ltrOk = ltr.begin(&Wire);
  if (!ltrOk) return;
  ltr.setMode(LTR390_MODE_UVS);
  ltr.setGain(LTR390_GAIN_3);
  ltr.setResolution(LTR390_RESOLUTION_18BIT);
  ltr.setThresholds(0, BRIGHT_ALS);               // Interrupt when ambient light count > BRIGHT_ALS.
  ltr.configInterrupt(true, LTR390_MODE_ALS, 1);  // Light (ALS) channel, 2 readings in a row.
}

void setupIna() {
  inaOk = i2cPresent(INA_ADDR);
  if (!inaOk) return;
  // Continuous bus+shunt+temp, 1052 us each, 16-sample average (smooths Pi load spikes).
  wr16be(INA_ADDR, INA_ADC_CONFIG, 0xFB6A);
  wr16be(INA_ADDR, INA_BUVL, (uint16_t)(LOW_BATT_V / 0.003125));
  // Transparent (not latched), compare against the averaged value, ALERT active low.
  wr16be(INA_ADDR, INA_DIAG_ALRT, 0x2000);
}

void setupGnss() {
  SerialGNSS.setTX(PIN_GNSS_TX);
  SerialGNSS.setRX(PIN_GNSS_RX);
  SerialGNSS.setFIFOSize(1024);
  SerialGNSS.begin(GNSS_BAUD);
  gnssOk = gnss.begin(SerialGNSS);
  if (!gnssOk) return;
  gnss.setUART1Output(COM_TYPE_UBX);              // Binary UBX only on UART1.
  gnss.setNavigationFrequency(5);                 // 5 positions per second.
  gnss.setAutoPVT(true);                          // GNSS pushes data; getPVT() never blocks.
}

// ===========================================================================
// SETUP (core 0)
// ===========================================================================
void setup() {
  pinMode(PIN_LAUNCH_OUT, OUTPUT);
  digitalWrite(PIN_LAUNCH_OUT, LOW);              // Not launched.
  armAtMs = ARM_DELAY_MS;

  Serial.begin(115200);
  while (!Serial && millis() < 3000) {}

  SerialPi.setTX(PIN_PI_TX);
  SerialPi.setRX(PIN_PI_RX);
  SerialPi.setFIFOSize(256);
  SerialPi.begin(PI_BAUD);

  queue_init(&logQueue, sizeof(LogLine), 24);
  core0Ready = true;                              // Lets core 1 start the SD card.

  Wire.begin();
  Wire.setClock(I2C_HZ);
  Serial.print("I2C devices:");
  for (uint8_t ad = 1; ad < 127; ad++) {
    if (i2cPresent(ad)) { Serial.print(" 0x"); Serial.print(ad, HEX); }
  }
  Serial.println();

  oledOk = oled.begin(SSD1306_SWITCHCAPVCC, 0x3C);
  if (!oledOk) oledOk = oled.begin(SSD1306_SWITCHCAPVCC, 0x3D);
  if (oledOk) {
    oled.clearDisplay();
    oled.setTextSize(1);
    oled.setTextColor(SSD1306_WHITE);
    oled.setCursor(0, 0);
  }
  report("OLED", oledOk);

  setupLsm();  report("LSM6DSO32", lsmOk);
  setupBno();  report(bnoAddr == 0x4B ? "BNO085@4B" : "BNO085", bnoOk);
  shtOk = sht.begin(SHT_ADDR); report("SHT31", shtOk);
  setupLtr();  report("LTR390", ltrOk);
  setupLps();  report("LPS28DFW", lpsOk);
  setupIna();  report("INA238", inaOk);
  setupGnss(); report("GNSS", gnssOk);

  analogReadResolution(12);

  // Interrupt pins. Active-low open-drain outputs get the internal pull-up.
  pinMode(PIN_LSM_INT1, INPUT_PULLDOWN);  attachInterrupt(digitalPinToInterrupt(PIN_LSM_INT1), isrLsm1, RISING);
  pinMode(PIN_LSM_INT2, INPUT_PULLDOWN);  attachInterrupt(digitalPinToInterrupt(PIN_LSM_INT2), isrLsm2, RISING);
  pinMode(PIN_LPS_INT, INPUT);            attachInterrupt(digitalPinToInterrupt(PIN_LPS_INT), isrLps, RISING);
  pinMode(PIN_SHT_ALERT, INPUT_PULLDOWN); attachInterrupt(digitalPinToInterrupt(PIN_SHT_ALERT), isrSht, RISING);
  pinMode(PIN_LTR_INT, INPUT_PULLUP);     attachInterrupt(digitalPinToInterrupt(PIN_LTR_INT), isrLtr, FALLING);
  pinMode(PIN_INA_ALERT, INPUT_PULLUP);   attachInterrupt(digitalPinToInterrupt(PIN_INA_ALERT), isrIna, FALLING);
  pinMode(PIN_BNO_INT, INPUT_PULLUP);     // Polled: low = BNO085 has data waiting.
  pinMode(PIN_GNSS_PPS, INPUT_PULLDOWN);  attachInterrupt(digitalPinToInterrupt(PIN_GNSS_PPS), isrPps, RISING);

  delay(1500);                                    // Time to read the checklist.
  Serial.println(CSV_HEADER);
  char detail[96];
  snprintf(detail, sizeof(detail), "sensors=%d%d%d%d%d%d%d%d", oledOk, lsmOk, bnoOk, shtOk,
           ltrOk, lpsOk, inaOk, gnssOk);
  logEvent("BOOT", detail);
}

// ===========================================================================
// SD CARD (core 1)
// ===========================================================================
bool openLogFile() {
  if (!SD.begin(PIN_SD_DAT3_CS, SPI1)) return false;
  for (int i = 0; i < 1000; i++) {
    snprintf(sdName, sizeof(sdName), "FLT%03d.CSV", i);
    if (!SD.exists(sdName)) break;
  }
  logFile = SD.open(sdName, FILE_WRITE);
  if (!logFile) return false;
  logFile.println(CSV_HEADER);
  logFile.flush();
  return true;
}

void setup1() {
  while (!core0Ready) delay(5);
  sdReady = openLogFile();
  sdFailed = !sdReady;
}

void loop1() {
  static uint32_t lastFlush = 0, lastRetry = 0;
  if (!sdReady) {                                 // No card yet: try again every 5 s.
    if (millis() - lastRetry > 5000) {
      lastRetry = millis();
      sdReady = openLogFile();
      sdFailed = !sdReady;
    }
    delay(50);
    return;
  }
  static LogLine item;                            // static: keeps 512 bytes off core 1's small stack.
  bool needFlush = false;
  while (queue_try_remove(&logQueue, &item)) {
    logFile.println(item.s);
    sdRows++;
    if (item.flushNow) needFlush = true;
  }
  if (needFlush || millis() - lastFlush > 1000) { // Flush at least once a second.
    logFile.flush();
    lastFlush = millis();
  }
  delay(2);
}

// ===========================================================================
// FAST LOOP: accelerometer + launch/burnout logic (100 Hz)
// ===========================================================================
void declareLaunch(const char* how) {
  if (state != PAD) return;
  state = BOOST;
  launchMs = millis();
  altAtLaunch = relAlt;                           // Climb is measured from here (pad may not be at power-on height).
  maxRiseSinceLaunch = 0;
  stillSinceMs = 0;
  digitalWrite(PIN_LAUNCH_OUT, HIGH);             // Tell the Pi to start recording.
  char d[64];
  snprintf(d, sizeof(d), "%s g=%.2f alt=%.1f", how, gTotal, relAlt);
  logEvent("LAUNCH", d);
}

void fastTick() {
  uint32_t now = millis();
  bool useLsm = lsmOk && !lsmDead;
  if (useLsm) {
    sensors_event_t a, g, t;
    lsm.getEvent(&a, &g, &t);
    accX = a.acceleration.x; accY = a.acceleration.y; accZ = a.acceleration.z;
    gyrX = g.gyro.x; gyrY = g.gyro.y; gyrZ = g.gyro.z;
    gTotal = sqrt(accX * accX + accY * accY + accZ * accZ) / GRAVITY;
    gyroDps = sqrt(gyrX * gyrX + gyrY * gyrY + gyrZ * gyrZ) * RAD2DEG;
    // Health check: on the pad the accelerometer must feel gravity (about 1 g).
    // Reading ~0 g for LSM_DEAD_MS means the chip or its I2C link has failed.
    if (state == PAD && gTotal < 0.2) {
      if (lsmZeroSinceMs == 0) lsmZeroSinceMs = now;
      if (now - lsmZeroSinceMs >= LSM_DEAD_MS) {
        lsmDead = true;
        logEvent("LSM_FAIL", bnoOk ? "using BNO085 accel" : "NO accelerometer left");
      }
    } else {
      lsmZeroSinceMs = 0;
    }
  } else if (bnoOk) {
    // Backup: the BNO085's own accelerometer = linear acceleration + gravity
    // (range +/-8 g, plenty for a 3 g trigger). Updated at 50 Hz by pollBno().
    float bx = linX + gravX, by = linY + gravY, bz = linZ + gravZ;
    gTotal = sqrt(bx * bx + by * by + bz * bz) / GRAVITY;
  } else {
    return;                                       // No accelerometer at all.
  }
  maxG = fmaxf(maxG, gTotal);
  maxGyro = fmaxf(maxGyro, gyroDps);

  // 50 ms rolling average: motor vibration can make single readings dip
  // below 3 g, and a single hard knock can spike far above it.
  gWindow[gWindowPos] = gTotal;
  gWindowPos = (gWindowPos + 1) % LAUNCH_AVG_SAMPLES;
  if (gWindowCount < LAUNCH_AVG_SAMPLES) gWindowCount++;
  float gAvg = 0;
  for (int i = 0; i < gWindowCount; i++) gAvg += gWindow[i];
  gAvg /= gWindowCount;
  gAvg50 = gAvg;

  if (state == PAD && now >= armAtMs) {
    // Launch = the average stays at or above LAUNCH_G for LAUNCH_HOLD_MS.
    // Any dip below restarts the timer. INT1 is only noted in the log.
    if (gAvg >= LAUNCH_G) {
      if (highGSinceMs == 0) highGSinceMs = now;
      if (now - highGSinceMs >= LAUNCH_HOLD_MS) {
        bool int1 = lsmInt1Flag || digitalRead(PIN_LSM_INT1) == HIGH;
        declareLaunch(useLsm ? (int1 ? "LSM+INT1" : "LSM") : "BNO085");
      }
    } else {
      highGSinceMs = 0;
      lsmInt1Flag = false;                        // That INT1 pulse was a bump, not a launch.
    }
  } else if (state == BOOST) {
    if (gTotal < BURNOUT_G) {
      if (lowGSinceMs == 0) lowGSinceMs = now;
      if (now - lowGSinceMs >= BURNOUT_MS) {
        state = COAST;
        char d[48];
        snprintf(d, sizeof(d), "t=%.2fs maxG=%.1f", (now - launchMs) / 1000.0, maxG);
        logEvent("BURNOUT", d);
      }
    } else {
      lowGSinceMs = 0;
    }
  }
}

// ===========================================================================
// SENSOR FRAME (5 Hz on pad, 20 Hz in flight)
// ===========================================================================
void pollBno() {
  if (!bnoOk) return;
  static uint32_t lastEventMs = 0;
  if (bno.wasReset()) enableBnoReports();
  // The BNO085 pulls INT low when a report is waiting; only then do we read,
  // so the I2C bus is not tied up asking for data that is not there.
  for (int n = 0; n < 6 && digitalRead(PIN_BNO_INT) == LOW; n++) {
    if (!bno.getSensorEvent(&bnoVal)) break;
    lastEventMs = millis();
    switch (bnoVal.sensorId) {
      case SH2_ROTATION_VECTOR:
        qi = bnoVal.un.rotationVector.i; qj = bnoVal.un.rotationVector.j;
        qk = bnoVal.un.rotationVector.k; qr = bnoVal.un.rotationVector.real;
        break;
      case SH2_LINEAR_ACCELERATION:
        linX = bnoVal.un.linearAcceleration.x; linY = bnoVal.un.linearAcceleration.y;
        linZ = bnoVal.un.linearAcceleration.z;
        break;
      case SH2_GRAVITY:
        gravX = bnoVal.un.gravity.x; gravY = bnoVal.un.gravity.y; gravZ = bnoVal.un.gravity.z;
        break;
    }
  }
  // Watchdog: no report for 2 s (INT stuck or chip hung) -> ask for the reports again.
  if (millis() - lastEventMs > 2000) {
    enableBnoReports();
    lastEventMs = millis();
  }
}

void pollGnss() {
  if (!gnssOk) return;
  gnss.checkUblox();                              // Pull bytes from the UART into the parser.
  if (!gnss.getPVT()) return;                     // No new solution yet (non-blocking with autoPVT).
  if (gnss.getFixType() >= 2) {
    lat = gnss.getLatitude() / 1e7;
    lon = gnss.getLongitude() / 1e7;
    gpsAlt = gnss.getAltitudeMSL() / 1000.0;
    sats = gnss.getSIV();
  } else {
    sats = gnss.getSIV();
  }
  // Fallback clock: GNSS UTC, only if the Pi has never sent the time.
  if (timeSrc == 0 && gnss.getDateValid() && gnss.getTimeValid() && gnss.getTimeFullyResolved()) {
    int64_t days = daysFromCivil(gnss.getYear(), gnss.getMonth(), gnss.getDay());
    int64_t ms = ((days * 24 + gnss.getHour()) * 60 + gnss.getMinute()) * 60 + gnss.getSecond();
    setEpochFrom(ms * 1000 + gnss.getMillisecond(), 2);
  }
}

void readSlowSensors(float dt) {
  static uint32_t lastSht = 0;
  if (lpsOk) {
    hpa = readPressureHpa();
    if (hpa != lastHpa) { lastHpa = hpa; lastHpaChangeMs = millis(); } // Live sensor = value keeps changing.
  }
  if (shtOk && millis() - lastSht >= SHT_MS) {
    lastSht = millis();
    float t, h;
    if (sht.readBoth(&t, &h)) { tempC = t; rh = h; }
  }
  if (inaOk) {
    vbus = rd16be(INA_ADDR, INA_VBUS) * 0.003125;           // 3.125 mV per count.
    amps = rd16be(INA_ADDR, INA_VSHUNT) * 0.000005 / SHUNT_OHMS; // 5 uV per count / R.
  }
  if (ltrOk && ltr.newDataAvailable()) {          // UV and light take turns.
    static bool uvMode = true;
    if (uvMode) { uvs = ltr.readUVS(); ltr.setMode(LTR390_MODE_ALS); }
    else        { als = ltr.readALS(); ltr.setMode(LTR390_MODE_UVS); }
    uvMode = !uvMode;
  }
  feathV = analogRead(PIN_VBAT) / 4095.0 * 3.3 * 2.0; // 100k/100k divider.

  // Derived values (same formulas as before)
  roll  = atan2(2 * (qr * qi + qj * qk), 1 - 2 * (qi * qi + qj * qj)) * RAD2DEG;
  pitch = asin(constrain(2 * (qr * qj - qk * qi), -1.0, 1.0)) * RAD2DEG;
  yaw   = atan2(2 * (qr * qk + qi * qj), 1 - 2 * (qj * qj + qk * qk)) * RAD2DEG;
  magTotal = sqrt(magX * magX + magY * magY + magZ * magZ);
  heading = atan2(magY, magX) * RAD2DEG;
  if (heading < 0) heading += 360;

  if (groundHpa == 0 && hpa > 300 && millis() > 2000) {
    groundHpa = hpa;                              // First good reading = pad level.
    lpsRearm();                                   // Arm the LPS28DFW height interrupt.
  }
  relAlt = 0;
  if (groundHpa > 0 && hpa > 0) relAlt = 44330.0 * (1.0 - pow(hpa / groundHpa, 0.1903));
  maxAlt = fmaxf(maxAlt, relAlt);

  dewC = 0;
  if (rh > 0) {
    float gam = log(rh / 100.0) + (17.62 * tempC) / (243.12 + tempC);
    dewC = 243.12 * gam / (17.62 - gam);
  }
  watts = vbus * amps;
  energyWh += watts * dt / 3600.0;
}

void handleInterrupts() {
  uint32_t now = millis();

  // LSM6DSO32 INT2: free fall (near apogee, or the payload dropping).
  if (lsmInt2Flag) {
    lsmInt2Flag = false;
    rd8(LSM_ADDR, LSM_WAKE_SRC);
    if (state != PAD && !freeFallSeen) {
      freeFallSeen = true;
      char d[40]; snprintf(d, sizeof(d), "alt=%.1f", relAlt);
      logEvent("FREEFALL", d);
    }
  }

  // LPS28DFW INT: set height above the pad reached.
  if (lpsIntFlag || (lpsOk && digitalRead(PIN_LPS_INT) == HIGH)) {
    lpsIntFlag = false;
    rd8(LPS_ADDR, LPS_INT_SRC);
    if (!altReached && groundHpa > 0 && relAlt > ALT_EVENT_M * 0.5) {  // Sanity check vs. our own altitude.
      altReached = true;
      char d[48]; snprintf(d, sizeof(d), "set=%.0fm alt=%.1f", ALT_EVENT_M, relAlt);
      logEvent("ALT", d);
    }
  }

  // LTR390 INT: brightness above BRIGHT_ALS (e.g. nose cone open / out of the tube).
  // Cross-checked against the reading itself in case the INT polarity is
  // not what the code expects (it is treated as active low).
  if (ltrIntFlag || (ltrOk && digitalRead(PIN_LTR_INT) == LOW)) {
    ltrIntFlag = false;
    if (!brightSeen && als >= BRIGHT_ALS * 0.8) {
      brightSeen = true;
      char d[40]; snprintf(d, sizeof(d), "als=%.0f", als);
      logEvent("BRIGHT", d);
    }
  }

  // SHT31 ALERT (default limits: above 60 C or 80 %RH).
  if (shtIntFlag || (shtOk && digitalRead(PIN_SHT_ALERT) == HIGH)) {
    shtIntFlag = false;
    if (!shtAlertSeen) {
      shtAlertSeen = true;
      char d[40]; snprintf(d, sizeof(d), "t=%.1f rh=%.0f", tempC, rh);
      logEvent("SHT", d);
    }
  }

  // INA238 ALERT: battery under LOW_BATT_V. Only reported after it stays low
  // for LOW_BATT_HOLD_MS. Recording carries on; the Pi just gets told.
  // The measured voltage is a backup in case the ALERT wire/setting is wrong.
  inaIntFlag = false;
  bool alertLow = inaOk && (digitalRead(PIN_INA_ALERT) == LOW || (vbus > 1.0 && vbus < LOW_BATT_V));
  if (alertLow) {
    if (inaLowSinceMs == 0) inaLowSinceMs = now;
    if (!lowBatt && now - inaLowSinceMs >= LOW_BATT_HOLD_MS) {
      lowBatt = true;
      char d[40]; snprintf(d, sizeof(d), "vbus=%.2f", vbus);
      logEvent("LOWBATT", d);
    }
  } else {
    inaLowSinceMs = 0;
  }
  if (lowBatt && vbus > LOW_BATT_CLEAR_V) {
    if (inaHighSinceMs == 0) inaHighSinceMs = now;
    if (now - inaHighSinceMs > 5000) {
      lowBatt = false;
      char d[40]; snprintf(d, sizeof(d), "vbus=%.2f", vbus);
      logEvent("LOWBATT_CLEAR", d);
    }
  } else {
    inaHighSinceMs = 0;
  }
}

void updateFlightState() {
  uint32_t now = millis();
  // (Launch is decided by acceleration only, in fastTick(). The barometer is
  // used after launch, for apogee and landing, which only decide when the Pi
  // stops recording; the Pi also stops on its own after MAX_RECORD_S.)

  // False-launch abort check (see the ABORT_ settings at the top).
  if (state != PAD && state != LANDED && launchMs) {
    float rise = relAlt - altAtLaunch;
    maxRiseSinceLaunch = fmaxf(maxRiseSinceLaunch, rise);
    bool still = gAvg50 > 0.8 && gAvg50 < 1.2 && gyroDps < ABORT_STILL_DPS;
    if (still) { if (stillSinceMs == 0) stillSinceMs = now; }
    else stillSinceMs = 0;
    bool baroWorking = lpsOk && groundHpa > 0 && hpa > 300 && hpa < 1100 &&
                       now - lastHpaChangeMs < BARO_FROZEN_MS;
    uint32_t since = now - launchMs;
    if (since >= ABORT_FROM_MS && since <= ABORT_UNTIL_MS && baroWorking &&
        maxRiseSinceLaunch < ABORT_MAX_RISE_M && stillSinceMs && now - stillSinceMs >= ABORT_STILL_MS) {
      char d[64];
      snprintf(d, sizeof(d), "rise=%.1fm g=%.2f t=%.1fs", maxRiseSinceLaunch, gAvg50, since / 1000.0);
      state = PAD;                                // Back to waiting for launch.
      launchMs = 0;
      digitalWrite(PIN_LAUNCH_OUT, LOW);
      highGSinceMs = lowGSinceMs = 0;
      gWindowCount = 0;
      apogeeSeen = freeFallSeen = false;
      maxG = 0;
      armAtMs = now + ARM_DELAY_MS;               // Short pause before detection runs again.
      logEvent("ABORT", d);
      return;
    }
  }
  // Apogee: altitude has come down APOGEE_DROP_M from the highest point.
  if ((state == BOOST || state == COAST) && now - launchMs > 2000 &&
      maxAlt > APOGEE_DROP_M && relAlt < maxAlt - APOGEE_DROP_M) {
    state = DESCENT;
    apogeeSeen = true;
    landedWindowMs = now;
    landedWindowAlt = relAlt;
    char d[48]; snprintf(d, sizeof(d), "max=%.1fm t=%.1fs", maxAlt, (now - launchMs) / 1000.0);
    logEvent("APOGEE", d);
  }
  // Landed: altitude steady for LANDED_STILL_MS, or the timeout.
  if (state == DESCENT) {
    if (fabsf(relAlt - landedWindowAlt) > LANDED_BAND_M) {
      landedWindowMs = now;
      landedWindowAlt = relAlt;
    } else if (now - landedWindowMs >= LANDED_STILL_MS) {
      state = LANDED;
      char d[48]; snprintf(d, sizeof(d), "alt=%.1f t=%.0fs", relAlt, (now - launchMs) / 1000.0);
      logEvent("LANDED", d);
    }
  }
  if (state != PAD && state != LANDED && now - launchMs > LANDED_TIMEOUT_MS) {
    state = LANDED;
    logEvent("LANDED", "timeout");
  }
}

uint16_t flagBits() {
  return (state != PAD) | (apogeeSeen << 1) | ((state == LANDED) << 2) | (lowBatt << 3) |
         (altReached << 4) | (brightSeen << 5) | (freeFallSeen << 6) | (shtAlertSeen << 7) |
         ((timeSrc != 0) << 8);
}

void writeFrame() {
  float flightS = launchMs ? (millis() - launchMs) / 1000.0 : 0;
  bool freeFallNow = gTotal < 0.3;
  char line[LOG_LINE_MAX], t[24];
  int n = snprintf(line, sizeof(line),
    "%s,%lu,%s,%.3f,%.3f,%.3f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.3f,%.2f,%.2f,%.0f,%.3f,%.3f,"
    "%.7f,%.7f,%.2f,%d,%.1f,%.1f,%.1f,%.3f,%.2f,%.2f,%.2f,%.2f,%.1f,%.1f,%.1f,",
    i64str(nowEpochMs(), t), (unsigned long)millis(), STATE_NAMES[state],
    accX, accY, accZ, gyrX, gyrY, gyrZ, qi, qj, qk, qr, hpa, tempC, rh, uvs, vbus, amps,
    lat, lon, gpsAlt, sats, yaw, pitch, roll, gTotal, relAlt, linX, linY, linZ, magX, magY, magZ);
  snprintf(line + n, sizeof(line) - n,
    "%.0f,%.0f,%.1f,%.2f,%.4f,%.2f,%.0f,%.2f,%d,%.2f,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%u",
    heading, als, dewC, watts, energyWh, maxG, maxGyro, flightS, freeFallNow, feathV,
    digitalRead(PIN_LSM_INT1), digitalRead(PIN_LSM_INT2), digitalRead(PIN_BNO_INT),
    digitalRead(PIN_INA_ALERT), digitalRead(PIN_SHT_ALERT), digitalRead(PIN_LPS_INT),
    digitalRead(PIN_LTR_INT), lowBatt, altReached, brightSeen, timeSrc);
  sdQueue(line, false);
  if (Serial) Serial.println(line);               // USB debug copy (only when a PC is connected).
}

void sendPiData() {
  char body[360], t[24];
  snprintf(body, sizeof(body),
    "D,%s,%s,%u,%.3f,%.3f,%.3f,%.3f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.1f,%.1f,%.1f,"
    "%.2f,%.2f,%.2f,%.2f,%.1f,%.0f,%.0f,%.3f,%.3f,%.7f,%.7f,%.1f,%d,%.2f",
    i64str(nowEpochMs(), t), STATE_NAMES[state], flagBits(),
    gTotal, accX, accY, accZ, gyrX, gyrY, gyrZ, qi, qj, qk, qr, yaw, pitch, roll,
    hpa, relAlt, maxAlt, tempC, rh, uvs, als, vbus, amps, lat, lon, gpsAlt, sats, maxG);
  piSend(body);
}

// ===========================================================================
// OLED
// ===========================================================================
void drawOled() {
  if (!oledOk) return;
  oled.ssd1306_command(SSD1306_DISPLAYON);        // In case a bus glitch switched it off.
  oled.clearDisplay();
  oled.setCursor(0, 0);
  float flightS = launchMs ? (millis() - launchMs) / 1000.0 : 0;
  int page = (millis() / PAGE_MS) % NUM_PAGES;
  if (state != PAD) page = 5;                     // In flight, always show STATUS.
  if (page == 0) {
    oled.print("Ax ");  oled.println(accX, 1);
    oled.print("Ay ");  oled.println(accY, 1);
    oled.print("Az ");  oled.println(accZ, 1);
    oled.print("Total "); oled.print(gTotal, 2); oled.println(" g");
    oled.print("P  ");  oled.print(hpa, 1); oled.println(" hPa");
    oled.print("T  ");  oled.print(tempC, 1); oled.print("C H "); oled.print(rh, 0); oled.println("%");
    oled.print("Dew "); oled.print(dewC, 1); oled.println(" C");
    oled.print("GPS "); oled.print(sats); oled.println(" sats");
  } else if (page == 1) {
    oled.println("ORIENTATION");
    oled.print("Yaw   "); oled.print(yaw, 1); oled.println(" deg");
    oled.print("Pitch "); oled.print(pitch, 1); oled.println(" deg");
    oled.print("Roll  "); oled.print(roll, 1); oled.println(" deg");
    oled.print("Gx "); oled.print(gyrX, 2); oled.println(" r/s");
    oled.print("Gy "); oled.print(gyrY, 2); oled.println(" r/s");
    oled.print("Gz "); oled.print(gyrZ, 2); oled.println(" r/s");
    oled.print("Rate "); oled.print(gyroDps, 0); oled.println(" dps");
  } else if (page == 2) {
    oled.println("MOTION / COMPASS");
    oled.print("LinX "); oled.print(linX, 2); oled.println(" m/s2");
    oled.print("LinY "); oled.print(linY, 2); oled.println(" m/s2");
    oled.print("LinZ "); oled.print(linZ, 2); oled.println(" m/s2");
    oled.print("Mag "); oled.print(magTotal, 1); oled.println(" uT");
    oled.print("Head "); oled.print(heading, 0); oled.println(" deg");
    oled.print("FreeFall "); oled.println(gTotal < 0.3 ? "YES" : "no");
    oled.print("Launch "); oled.println(launchMs ? "YES" : "no");
  } else if (page == 3) {
    oled.println("ALTITUDE / LIGHT");
    oled.print("Alt "); oled.print(relAlt, 1); oled.println(" m");
    oled.print("Max "); oled.print(maxAlt, 1); oled.println(" m");
    oled.print("P   "); oled.print(hpa, 2); oled.println(" hPa");
    oled.print("UV  "); oled.println(uvs, 0);
    oled.print("Lt  "); oled.println(als, 0);
    oled.print("GPSalt "); oled.print(gpsAlt, 0); oled.println(" m");
    oled.print("Lat "); oled.println(lat, 4);
  } else if (page == 4) {
    oled.println("POWER / FLIGHT");
    oled.print("Batt "); oled.print(vbus, 2); oled.println(lowBatt ? " V LOW!" : " V");
    oled.print("I "); oled.print(amps, 2); oled.println(" A");
    oled.print("P "); oled.print(watts, 2); oled.println(" W");
    oled.print("E "); oled.print(energyWh, 3); oled.println(" Wh");
    oled.print("Feather "); oled.print(feathV, 2); oled.println(" V");
    oled.print("MaxG "); oled.println(maxG, 2);
    oled.print("Flight "); oled.print(flightS, 1); oled.println(" s");
  } else {
    oled.print("STATE "); oled.println(STATE_NAMES[state]);
    oled.print("T+ "); oled.print(flightS, 1); oled.print("s  G "); oled.println(gTotal, 1);
    oled.print("Alt "); oled.print(relAlt, 0); oled.print(" max "); oled.println(maxAlt, 0);
    oled.print("SD "); oled.print(sdReady ? sdName : "NO CARD"); oled.print(" d"); oled.println((unsigned long)sdDrops);
    oled.print("Pi "); oled.print(millis() - lastPiMsgMs < 15000 ? "link" : "----");
    oled.println(piRecording ? " REC" : "");
    oled.print("Clock "); oled.println(timeSrc == 1 ? "RTC" : timeSrc == 2 ? "GNSS" : "none");
    oled.print(altReached ? "ALT " : "    "); oled.print(brightSeen ? "LIT " : "    ");
    oled.print(lowBatt ? "LOWBAT " : ""); oled.println(freeFallSeen ? "FF" : "");
    oled.print("PPS "); oled.println((unsigned long)ppsCount);
  }
  oled.display();
}

// ===========================================================================
// LOOP (core 0)
// ===========================================================================
void loop() {
  static uint32_t lastFast = 0, lastFrame = 0, lastPi = 0, lastOled = 0;
  uint32_t now = millis();

  pollPi();
  pollBno();
  pollGnss();

  if (now - lastFast >= FAST_MS) {                // 100 Hz launch detection.
    lastFast = now;
    fastTick();
  }

  bool flying = state != PAD && state != LANDED;
  uint32_t frameMs = flying ? FRAME_FLIGHT_MS : FRAME_PAD_MS;
  if (now - lastFrame >= frameMs) {
    float dt = lastFrame ? (now - lastFrame) / 1000.0 : 0;
    lastFrame = now;
    readSlowSensors(dt);
    handleInterrupts();
    updateFlightState();
    writeFrame();
  }

  if (now - lastPi >= (flying ? PI_FLIGHT_MS : PI_PAD_MS)) {
    lastPi = now;
    sendPiData();
  }

  if (now - lastOled >= (flying ? OLED_FLIGHT_MS : OLED_PAD_MS)) {
    lastOled = now;
    drawOled();
  }
}
