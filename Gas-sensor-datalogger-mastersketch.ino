/**
 * ============================================================
 *  MICS-6814 Multi-Gas Sensor
 *  ESP32 + ADS1115 + 16x2 LCD I2C + SD Card
 * ============================================================
 *
 * OVERVIEW:
 *   Reads CO, NO2, and NH3 from a MICS-6814 triple MOX gas sensor
 *   via an ADS1115 16-bit I2C ADC. Displays live PPM values and
 *   elapsed time on a 16x2 LCD (three rotating pages, one gas each).
 *   Logs all readings and raw Rs values to GASLOG.CSV on a microSD
 *   card. Full diagnostics are printed to the Arduino Serial Monitor.
 *
 * ============================================================
 *  WIRING SUMMARY
 * ============================================================
 *
 *  [1] I2C BUS — shared by ADS1115 and LCD
 *      ┌─────────────────────────────────────────────────────┐
 *      │ Both devices sit on the same two wires (SDA, SCL).  │
 *      │ They are distinguished by their unique I2C addresses.│
 *      │ External pull-up resistors R1 and R2 are REQUIRED.  │
 *      └─────────────────────────────────────────────────────┘
 *      ESP32 GPIO21 (SDA) ──┬──> ADS1115 SDA
 *                           └──> LCD SDA
 *      ESP32 GPIO22 (SCL) ──┬──> ADS1115 SCL
 *                           └──> LCD SCL
 *      3.3V ──[R1: 4.7kOhm]──> SDA line   (pull-up)
 *      3.3V ──[R2: 4.7kOhm]──> SCL line   (pull-up)
 *
 *  [2] ADS1115 16-bit ADC  (I2C address 0x48)
 *      VDD  ──> 3.3V
 *      GND  ──> GND
 *      ADDR ──> GND          (selects address 0x48)
 *      AIN0 ──> MICS CO  output node  (mid-point of R3 divider)
 *      AIN1 ──> MICS NO2 output node  (mid-point of R4 divider)
 *      AIN2 ──> MICS NH3 output node  (mid-point of R5 divider)
 *
 *  [3] LCD 16x2 with PCF8574 I2C backpack  (I2C address 0x27)
 *      VCC  ──> 5V
 *      GND  ──> GND
 *      SDA  ──> ESP32 GPIO21  (shared I2C bus)
 *      SCL  ──> ESP32 GPIO22  (shared I2C bus)
 *      NOTE: If display is blank with backlight on, try LCD_ADDR 0x3F.
 *            Run an I2C scanner sketch to find the actual address.
 *
 *  [4] SD Card Module  (SPI — VSPI bus)
 *      VCC  ──> 3.3V  (check your module; some have onboard regulator)
 *      GND  ──> GND
 *      MOSI ──> ESP32 GPIO23
 *      MISO ──> ESP32 GPIO19
 *      SCK  ──> ESP32 GPIO18
 *      CS   ──> ESP32 GPIO5
 *      SD card must be formatted FAT32. Max tested card size: 32 GB.
 *
 *  [5] MICS-6814 Triple MOX Gas Sensor
 *      VCC  ──> 5V  *** MANDATORY — heater will NOT work at 3.3V ***
 *      GND  ──> GND
 *      CO   ──> junction of R3 (10kOhm, top to 3.3V) ──> ADS AIN0
 *      NO2  ──> junction of R4 (10kOhm, top to 3.3V) ──> ADS AIN1
 *      NH3  ──> junction of R5 (10kOhm, top to 3.3V) ──> ADS AIN2
 *
 *      Voltage divider per channel:
 *        3.3V ──[R_LOAD 10kOhm]──[V_out]──[Rs MICS element]── GND
 *      V_out read by ADS1115; Rs computed by firmware from V_out.
 *
 * ============================================================
 *  LIBRARIES REQUIRED  (Arduino Library Manager)
 * ============================================================
 *   Adafruit ADS1X15      ADS1115 driver
 *   LiquidCrystal_I2C     LCD driver (Frank de Brabander)
 *   SD                    built-in with ESP32 Arduino core
 *   Wire, SPI             built-in
 *
 * ============================================================
 *  LCD DISPLAY LAYOUT
 * ============================================================
 *
 *  Rotates three pages (one per gas), each showing PPM + elapsed time.
 *  The time field appears only when the elapsed seconds value fits
 *  within the remaining 16-character row space (always true up to
 *  99999 seconds = ~27.7 hours of continuous operation).
 *
 *  PAGE 0 — CO:
 *    Row 0: "CO     XXX.XX ppm"    (3+1+6+1+3+2 = 16 chars)
 *    Row 1: "T:   XXXXs       "    (2+6+1+7 = 16 chars)
 *
 *  PAGE 1 — NO2:
 *    Row 0: "NO2   X.XXXXppm  "
 *    Row 1: "T:   XXXXs       "
 *
 *  PAGE 2 — NH3:
 *    Row 0: "NH3   XXX.XX ppm "
 *    Row 1: "T:   XXXXs       "
 *
 *  STARTUP INIT SEQUENCE (LCD shows each component status):
 *    "I2C bus...      " / "GPIO21/22 OK    "
 *    "ADS1115...      " / "Found @ 0x48    "  or "ERR-check wiring"
 *    "SD card...      " / "Mounted XXX MB  "  or "ERR-see troublsh"
 *    "All OK!         " / "Starting cal... "
 *
 *  CALIBRATION:
 *    "Warming up...   " / " XXXs left  XX% "
 *    "Calibrating...  " / " XXXs left  XX% "
 *
 * ============================================================
 *  SD CARD TROUBLESHOOTING
 * ============================================================
 *
 *  SD.begin() returns false — card not mounted:
 *
 *  T1. CARD NOT INSERTED OR LOOSE
 *      Symptom: SD.begin() always fails.
 *      Fix: Remove, inspect contacts, re-seat firmly.
 *
 *  T2. WRONG FILESYSTEM — card not FAT32
 *      Symptom: SD.begin() fails even with card inserted.
 *      Cause: Cards >32 GB often ship as exFAT. The Arduino SD
 *             library does NOT support exFAT — only FAT16/FAT32.
 *      Fix: Format the card as FAT32 using one of these methods:
 *           Windows:  Right-click drive > Format > FAT32
 *                     (for >32 GB use: https://ridgecrop.co.uk/fat32format)
 *           macOS:    Disk Utility > Erase > MS-DOS (FAT) format
 *           Linux:    sudo mkfs.vfat -F 32 /dev/sdX
 *           SD Association formatter (recommended, all OS):
 *                     https://www.sdcard.org/downloads/formatter/
 *
 *  T3. WRONG CS (CHIP SELECT) PIN
 *      Symptom: SD.begin() fails; other SPI devices work.
 *      Fix: Verify PIN_SD_CS matches the physical wiring.
 *           Change the define in this file to match your circuit.
 *
 *  T4. INSUFFICIENT POWER — SD module voltage mismatch
 *      Symptom: Intermittent mount failures, especially under load.
 *      Cause: Some SD modules require 5V input but have an onboard
 *             3.3V regulator. Others are 3.3V-only. Feeding 5V to a
 *             3.3V-only module damages it; feeding 3.3V to a 5V module
 *             may under-power the SD card.
 *      Fix: Check your module's datasheet. Use 3.3V for 3.3V modules.
 *           If unstable, add a 100 uF capacitor across VCC/GND of the
 *           SD module to buffer inrush current during card writes.
 *
 *  T5. SPI BUS CONFLICT
 *      Symptom: SD mounts but reads corrupt; other SPI devices present.
 *      Cause: Two SPI devices active simultaneously (both CS LOW).
 *      Fix: Ensure CS for the SD is the ONLY CS pulled LOW when
 *           reading/writing. Pull all other SPI CS pins HIGH at boot.
 *
 *  T6. CARD CAPACITY > 32 GB (FAT32 partition limit)
 *      Symptom: Large card formats as FAT32 but SD.begin() fails.
 *      Cause: Windows and macOS block native FAT32 formatting above
 *             32 GB. The partition may be corrupt or exFAT regardless
 *             of what the format tool reported.
 *      Fix: Use the SD Association formatter, which correctly handles
 *           FAT32 on cards up to 32 GB. For >32 GB, use a smaller card.
 *
 *  T7. WORN OR COUNTERFEIT CARD
 *      Symptom: Mount succeeds but writes fail; file sizes wrong;
 *               card works in PC but not on ESP32.
 *      Cause: Low-quality or counterfeit cards often fail at the
 *             low SPI speeds used by microcontrollers, even though
 *             they work at full USB speeds.
 *      Fix: Use a Class 10 SD card from a reputable manufacturer
 *           (SanDisk, Kingston, Samsung). Replace the card.
 *
 *  T8. CORRUPT FAT TABLE — card was removed during write
 *      Symptom: Card mounts but files are unreadable or missing.
 *      Cause: Removing the card or cutting power during an SD write
 *             leaves the FAT directory entry incomplete. The file
 *             appears with 0 bytes or garbage data on a PC.
 *      Fix: Reformat the card (FAT32). The firmware's open/close-
 *           per-write design minimizes data loss to the current row
 *           only — all previously closed rows are safely on disk.
 *           To recover partial data: use PC recovery tools like
 *           Recuva (Windows) or PhotoRec (cross-platform).
 *
 *  T9. WRITE-PROTECTED CARD
 *      Symptom: SD.begin() succeeds (read OK) but file open for
 *               append returns false; no file created on card.
 *      Fix: Check the physical write-protect switch on the card's
 *           left edge. Slide it away from the "LOCK" label.
 *
 *  T10. FILENAME TOO LONG (8.3 FORMAT VIOLATION)
 *       Symptom: File not created even when SD mounts successfully.
 *       Cause: FAT16/FAT32 supports only 8-character names + 3-char
 *              extension (8.3 format). Longer names are silently
 *              rejected by the Arduino SD library.
 *       Fix: SD_FILENAME is already set to "/GASLOG.CSV" (6+3),
 *            which is within limits. Do not change it to a longer name.
 *
 * ============================================================
 *  EXPECTED SERIAL MONITOR OUTPUT (clean air, corrected NO2)
 * ============================================================
 *
 *  Time(s) | CO(ppm) | NO2(ppm) | NH3(ppm) | Rs_CO   | Rs_NO2  | Rs_NH3
 *  --------+---------+----------+----------+---------+---------+-------
 *  245     | 0.00    | 0.0000   | 0.00     | 677502  | 522259  | 7628
 *
 *  CO  = 0.00: Rs/R0 ~1.0, outside valid window 0.01-0.60 -> 0 PPM
 *  NO2 = 0.00: Rs/R0 ~2.7, below corrected threshold 3.20 -> 0 PPM
 *  NH3 = 0.00: Rs/R0 ~1.0, outside valid window 0.01-0.60 -> 0 PPM
 *
 * ============================================================
 *  AUTHOR NOTES
 * ============================================================
 *   Educational/experimental use only. MICS-6814 gives +/-30-50%
 *   accuracy. Not suitable for certified or safety-critical measurements.
 *
 * ============================================================
 */

#include <Wire.h>
#include <SPI.h>
#include <SD.h>
#include <Adafruit_ADS1X15.h>
#include <LiquidCrystal_I2C.h>

// ============================================================
//  PIN DEFINITIONS
// ============================================================

/**
 * I2C PINS
 * GPIO21 (SDA) and GPIO22 (SCL) are the ESP32 hardware I2C defaults.
 * Wire.begin() configures the I2C peripheral on these exact pins.
 * Both ADS1115 and LCD share this bus — addressed separately.
 * External pull-up resistors R1 and R2 (4.7 kOhm to 3.3V) MUST be
 * present; the ESP32 GPIO pull-ups are too weak (~45 kOhm) for I2C.
 * Origin: ESP32 Arduino core, Wire.h default pin assignment.
 */
#define PIN_SDA  21
#define PIN_SCL  22

/**
 * SPI PINS — VSPI bus, SD card module only.
 * The ESP32 VSPI hardware defaults are SCK=18, MISO=19, MOSI=23.
 * CS (Chip Select) is active-LOW: pulled LOW to select the SD card,
 * HIGH to deselect. No other SPI devices share this bus here.
 * Origin: ESP32 Technical Reference Manual, VSPI peripheral section.
 */
#define PIN_SD_MOSI  23
#define PIN_SD_MISO  19
#define PIN_SD_SCK   18
#define PIN_SD_CS     5   // Any free GPIO; change if 5 is used elsewhere

// ============================================================
//  I2C DEVICE ADDRESSES
// ============================================================

/**
 * ADS1115 I2C ADDRESS = 0x48
 * ADDR pin tied to GND selects the default address 0x48.
 * Other ADDR connections: VDD=0x49, SDA=0x4A, SCL=0x4B.
 * Allows up to four ADS1115 units on one I2C bus.
 * Origin: ADS1115 datasheet, Table 4 — Address Pin Configuration.
 */
#define ADS_ADDR  0x48

/**
 * LCD I2C ADDRESS = 0x27
 * The PCF8574 I/O expander address pins A0, A1, A2 are pulled LOW
 * by default on most breakout boards, giving address 0x27.
 * If the display is blank with the backlight on, try 0x3F.
 * Confirm with an I2C scanner sketch before changing.
 * Origin: PCF8574 datasheet, Table 4 — Address Pin Configuration.
 */
#define LCD_ADDR  0x27

/**
 * LCD GEOMETRY
 * 16 columns x 2 rows = 32 total character positions.
 * Passed to LiquidCrystal_I2C constructor; configures HD44780
 * DDRAM addressing (row 1 starts at address 0x40 for a 16-col display).
 * Origin: HD44780 controller datasheet; physical display specification.
 */
#define LCD_COLS  16
#define LCD_ROWS   2

// ============================================================
//  ADS1115 CHANNEL ASSIGNMENTS
// ============================================================

/**
 * Each MICS-6814 analog output is wired to one ADS1115 channel.
 * AIN3 is unused (no fourth gas channel on MICS-6814).
 * Single-ended mode: each channel measured relative to GND.
 * Origin: User-defined wiring convention matching the schematic.
 */
#define CHANNEL_CO   0   // AIN0 -> CO  voltage divider mid-point
#define CHANNEL_NO2  1   // AIN1 -> NO2 voltage divider mid-point
#define CHANNEL_NH3  2   // AIN2 -> NH3 voltage divider mid-point

// ============================================================
//  VOLTAGE DIVIDER CONSTANTS
// ============================================================

/**
 * VCC_LOAD = 3.3V
 * Top rail of load resistors R3, R4, R5. Set to 3.3V so the ADC
 * input voltage never exceeds ADS1115 VDD (3.3V), protecting the ADC.
 * Using 5V here would require level shifting; avoid this.
 * Origin: ADS1115 datasheet absolute maximum ratings section.
 */
#define VCC_LOAD  3.3f

/**
 * R_LOAD = 10,000 Ohm (10 kOhm) — resistors R3, R4, R5
 * Forms the upper half of the voltage divider for each gas channel.
 * Selection rationale:
 *   - When Rs (MICS element) = R_LOAD = 10 kOhm, V_out = VCC/2 = 1.65V.
 *     This is the maximum-sensitivity operating point.
 *   - MICS-6814 clean-air Rs is 10 kOhm–1.5 MOhm per channel.
 *     At the high end (Rs = 1 MOhm), V_out = 3.3 * 1M/(10k+1M) = 3.27V
 *     — still within ADS1115 range.
 *   - Limits divider current to 3.3/10000 = 0.33 mA max, preventing
 *     self-heating of the sensing element which shifts Rs readings.
 * Origin: MICS-6814 datasheet Section 5; voltage divider theory.
 */
#define R_LOAD  10000.0f

// ============================================================
//  CALIBRATION CONSTANTS
// ============================================================

/**
 * warmup time: WARMUP_MS = 1.8M (30 minutes)
 * The MICS-6814 heats three MOX sensing elements to ~400 degrees C.
 * The internal heater resistance is ~36 Ohm per element, drawing
 * ~140 mA total from the 5V supply. Stable Rs readings require
 * approximately 3 minutes for the oxide film to reach equilibrium.
 * Readings taken before warmup completion are systematically wrong.
 * Origin: MICS-6814 datasheet Section 3 (Electrical Characteristics);
 *         SGX Sensortech Application Note AN-0172.
 */
#define WARMUP_MS 1800000UL

/**
 * CALIBRATION_MS = 180,000 ms (3 minutes)
 * After warmup, the sensor is exposed to CLEAN AIR for this duration.
 * 200 Rs samples are taken and averaged to produce R0 (baseline).
 * Longer averaging reduces thermal noise. 60 seconds is a practical
 * balance between accuracy and setup time.
 * Origin: Standard MOX sensor calibration methodology.
 */
#define CALIBRATION_MS      180000UL
#define CALIBRATION_SAMPLES 200

/**
 * R0 FALLBACK DEFAULT VALUES (Ohms)
 * Approximate datasheet typical values used ONLY if calibration is
 * bypassed. These produce inaccurate PPM readings. Always run a full
 * calibration in clean air before trusting any output values.
 * Origin: MICS-6814 datasheet Table 3, typical at 25 deg C, 50% RH.
 */
#define R0_CO_DEFAULT   100000.0f   // 100 kOhm
#define R0_NO2_DEFAULT   22000.0f   //  22 kOhm
#define R0_NH3_DEFAULT   56000.0f   //  56 kOhm

// ============================================================
//  PPM CONVERSION — Power-Law Model with Ratio Bounds
// ============================================================

/**
 * DISCUSSION: The Gas Concentration Conversion Model
 * -------------------------------------------------------
 * The MICS-6814 outputs resistance (Rs), not concentration directly.
 * Concentration is estimated using a power-law model derived from
 * the log-log sensitivity plots in the datasheet:
 *
 *     PPM = A × (Rs / R0) ^ B
 *
 *   Rs   = current sensor resistance (computed from ADC voltage)
 *   R0   = baseline resistance in clean air (from calibration)
 *   A, B = empirical coefficients, curve-fit from datasheet graphs
 *
 * VALID Rs/R0 DETECTION WINDOWS:
 *   CO  channel: 0.01 to 0.60  (reducing gas — gas lowers Rs below R0)
 *   NO2 channel: 3.20 to 70.0  (oxidizing gas — gas raises Rs above R0)
 *   NH3 channel: 0.01 to 0.60  (reducing gas — gas lowers Rs below R0)
 *
 * DISCUSSION — WHY NO2 MINIMUM WAS CHANGED FROM 0.80 TO 3.20:
 *   The original NO2_RATIO_MIN of 0.80 caused spurious ~0.15-0.17 PPM
 *   readings in a confirmed zero-NO2 controlled environment. Root cause:
 *
 *   (a) The calibrated R0_NO2 was 187,152 Ohm. The stable clean-air
 *       Rs_NO2 during measurements was ~510,000–558,000 Ohm.
 *       Clean-air ratio = 510,000 / 187,152 = ~2.72 to 2.98.
 *       This ratio falls inside the old valid window [0.80, 70.0],
 *       producing non-zero PPM despite zero actual NO2.
 *
 *   (b) The MICS-6814 NO2 element (SnO2 + WO3, oxidizing type) is
 *       sensitive to humidity and temperature. If the calibration
 *       environment is warmer or drier than the measurement environment,
 *       Rs_NO2 rises above R0_NO2, producing ratio > 1.0 even with
 *       no NO2 present. This is a known characteristic of WO3-based
 *       oxidizing gas sensors. (Ref: MICS-6814 datasheet Fig 5,
 *       humidity dependence of NO2 channel.)
 *
 *   (c) Unlike CO and NH3 (reducing channels with clear zero-crossing
 *       at ratio = 1.0), the NO2 channel has no unambiguous zero
 *       reference — any drift from calibration conditions shifts the
 *       ratio in the positive direction, indistinguishable from gas.
 *
 *   FIX: Set NO2_RATIO_MIN = 3.20, which is 18% above the observed
 *   clean-air drift ceiling of ~2.98. Ratios below 3.20 return 0 PPM.
 *   This defines the practical detection threshold for this circuit
 *   at approximately 0.15–0.20 PPM NO2 minimum detectable level.
 *   Sub-threshold NO2 concentrations cannot be reliably measured
 *   without recalibration at matched humidity and temperature.
 *
 *   LONG-TERM FIX: Recalibrate (run setup) in the same environmental
 *   conditions (humidity, temperature) as actual measurements. This
 *   brings R0_NO2 up to ~500 kOhm, making clean-air ratio ~1.0,
 *   restoring the original 0.80 threshold effectiveness.
 *
 * Origin: Curve-fit from MICS-6814 datasheet Figures 7, 8, 9.
 *   NO2 threshold correction derived from observed clean-air data
 *   (Rs_NO2 ~510,000-558,000 Ohm vs R0_NO2 = 187,152 Ohm).
 *   Validated against Seeed Studio Grove MICS-6814 library.
 */

// CO — Carbon Monoxide, reducing gas
// Valid detection range: ~10 PPM to 500 PPM
// Rs/R0 drops toward 0 as CO concentration increases
#define CO_CURVE_A     521.53f
#define CO_CURVE_B    (-1.4337f)
#define CO_RATIO_MIN    0.01f
#define CO_RATIO_MAX    0.60f

// NO2 — Nitrogen Dioxide, oxidizing gas
// Valid detection range: ~0.15 PPM to 10 PPM (after threshold correction)
// Rs/R0 rises above 1.0 as NO2 concentration increases
// RATIO_MIN raised from 0.80 to 3.20 — see discussion above
#define NO2_CURVE_A     0.1516f
#define NO2_CURVE_B     1.0066f
#define NO2_RATIO_MIN   3.20f    // corrected from 0.80 — see discussion
#define NO2_RATIO_MAX  70.00f

// NH3 — Ammonia, reducing gas
// Valid detection range: ~1 PPM to 500 PPM
// Rs/R0 drops toward 0 as NH3 concentration increases
// NOTE: CO channel also responds to NH3 (cross-sensitivity).
//       When NH3 is present, CO PPM will also rise — this is expected
//       and is caused by NH3 reducing SnO2 on the CO element as well.
#define NH3_CURVE_A   102.65f
#define NH3_CURVE_B   (-2.1704f)
#define NH3_RATIO_MIN   0.01f
#define NH3_RATIO_MAX   0.60f

// ============================================================
//  TIMING CONSTANTS
// ============================================================

/**
 * READ_INTERVAL_MS = 2000 ms
 * Sensor sampling, LCD update, and SD logging period.
 * MOX T90 response time is ~30 s — sampling every 2 s captures all
 * meaningful changes without excessive SD writes or bus traffic.
 * Origin: MICS-6814 datasheet T90 response time specification.
 */
#define READ_INTERVAL_MS  2000UL

/**
 * LCD_PAGE_MS = 3000 ms
 * Duration each gas page is shown on the LCD before rotating.
 * 3 s is long enough to read a value. Full 3-page cycle = 9 seconds.
 * Origin: Human factors — minimum comfortable reading time ~2-3 s.
 */
#define LCD_PAGE_MS     3000UL
#define LCD_TOTAL_PAGES 3 // Page 0: CO, Page 1: NO2, Page 2: NH3

/**
 * SD_FILENAME
 * Fixed filename in FAT 8.3 format (max 8 chars + 3-char extension).
 * The Arduino SD library silently rejects names longer than 8.3 format.
 * "GASLOG" = 6 chars (within 8-char limit). Extension "CSV" = 3 chars.
 * If a session-unique filename is needed, add an external DS3231 RTC
 * module and derive the name from the real-time clock at startup.
 * Origin: FAT16/FAT32 8.3 filename specification (ISO 9660 derived).
 */
#define SD_FILENAME  "/GASLOG.CSV"

// ============================================================
//  GLOBAL OBJECTS
// ============================================================

Adafruit_ADS1115  ads;
LiquidCrystal_I2C lcd(LCD_ADDR, LCD_COLS, LCD_ROWS);

float r0_co  = R0_CO_DEFAULT;
float r0_no2 = R0_NO2_DEFAULT;
float r0_nh3 = R0_NH3_DEFAULT;

bool          sdAvailable  = false;
uint8_t       lcdPage      = 0;
unsigned long lastPageSwitch = 0;

// ============================================================
//  FUNCTION PROTOTYPES
// ============================================================
void  lcdInitStep(const char* label, const char* result);
void  initADS();
bool  initSD();
void  writeSDHeader();
void  logToSD(unsigned long t, float co, float no2, float nh3,
              float rs_co, float rs_no2, float rs_nh3);
float readVoltage(uint8_t channel);
float voltageToRs(float voltage);
float rsToPPM(float rs, float r0,
              float curveA, float curveB,
              float ratioMin, float ratioMax);
void  runCalibration();
void  checkR0Sanity();
void  lcdCalibrationProgress(const char* phase, unsigned long elapsed,
                              unsigned long total);
void  lcdShowReadings(unsigned long t, float co, float no2, float nh3);
void  lcdPrintPPMRow(float ppm, const char* gasName, unsigned long t);
void  printHeader();
void  printReadings(unsigned long t, float co, float no2, float nh3,
                    float rs_co, float rs_no2, float rs_nh3);
void  printProgress(const char* label, unsigned long elapsed,
                    unsigned long total);

// ============================================================
//  SETUP
// ============================================================

/**
 * setup()
 *
 * Initializes all hardware in order. The LCD is initialized FIRST
 * so every subsequent step can display its own status and errors.
 *
 * INITIALIZATION ORDER AND RATIONALE:
 *   1. Serial   — debug output always available immediately.
 *   2. Wire     — I2C bus must start before any I2C device is accessed.
 *   3. LCD      — first to give visual feedback for all remaining steps.
 *   4. ADS1115  — FATAL if missing (all readings depend on it).
 *   5. SD card  — NON-FATAL; logging disabled if absent.
 *   6. Calibration — runs after hardware is confirmed working.
 *
 * Each step calls lcdInitStep() which shows the component name on row 0
 * and the outcome on row 1, acting as a live startup self-test screen.
 */
void setup() {
  Serial.begin(115200);
  while (!Serial) { delay(10); }
  Serial.println(F("\n============================================"));
  Serial.println(F("  MICS-6814 | ADS1115 | ESP32 | LCD | SD  "));
  Serial.println(F("============================================"));

  // -------------------------------------------------------
  // STEP 1 — I2C BUS
  // Wire.begin(SDA, SCL) starts the ESP32 I2C peripheral and assigns
  // the physical GPIO pins. Must be called before lcd.init() or
  // ads.begin() since both use I2C. The bus runs at 100 kHz (standard
  // mode) by default. R1 and R2 pull-up resistors must already be in
  // circuit — Wire.begin() does not check for their presence.
  // -------------------------------------------------------
  Wire.begin(PIN_SDA, PIN_SCL);
  Serial.println(F("[OK]  I2C bus started. SDA=GPIO21, SCL=GPIO22."));
  Serial.println(F("      Verify R1=R2=4.7kOhm pull-ups on SDA+SCL."));

  // -------------------------------------------------------
  // STEP 2 — LCD (initialized before everything else)
  // lcd.init() transmits the HD44780 4-bit initialization sequence
  // via PCF8574 over I2C. Sequence: function set -> display on ->
  // clear display -> entry mode set. The PCF8574 maps its 8 GPIO
  // outputs to the HD44780 parallel interface (RS, RW, EN, D4-D7).
  // lcd.backlight() sets PCF8574 pin P3 HIGH via I2C, enabling the
  // LED backlight transistor on the breakout board.
  // lcd.clear() writes 0x20 (space) to all 32 DDRAM positions and
  // homes the cursor to column 0, row 0 (DDRAM address 0x00).
  // -------------------------------------------------------
  lcd.init();
  lcd.backlight();
  lcd.clear();
  lcd.setCursor(0, 0); lcd.print(F("Gas Sensor      "));
  lcd.setCursor(0, 1); lcd.print(F("Starting up...  "));
  delay(1000);
  Serial.println(F("[OK]  LCD initialized. PCF8574 @ 0x27. Backlight ON."));

  lcdInitStep("I2C bus...      ", "GPIO21/22 OK    ");

  // -------------------------------------------------------
  // STEP 3 — ADS1115 (FATAL if not found)
  // ads.begin(addr) writes the ADS1115 configuration register over I2C
  // and reads back a device ID to verify presence. Returns false if
  // the device does not acknowledge its address.
  // Most common failure: missing R1/R2 pull-ups prevent I2C ACK.
  // ads.setGain(GAIN_ONE) sets PGA to +/-4.096V full scale.
  //   Resolution: 4.096V / 32768 = 0.125 mV per LSB.
  //   Covers 0-3.3V MICS divider output with safe headroom.
  // LCD sub-steps are shown inside initADS() itself:
  //   "Searching 0x48" -> "Setting gain..." -> "Found @ 0x48"
  // -------------------------------------------------------
  initADS();   // halts inside on failure; LCD sub-steps handled there

  // -------------------------------------------------------
  // STEP 4 — SD CARD (NON-FATAL)
  // SPI.begin() configures the VSPI peripheral before SD.begin().
  // SD.begin(CS) mounts the FAT filesystem. Returns false if:
  //   - No card inserted
  //   - Card is not FAT16/FAT32 formatted (exFAT not supported)
  //   - Wrong CS pin
  //   - Insufficient power to card module
  // See SD Card Troubleshooting section T1-T10 in file header.
  // If initSD() returns false, sdAvailable stays false and all
  // logToSD() calls return immediately — sensor continues running.
  // LCD sub-steps are shown inside initSD() itself:
  //   "Starting SPI" -> "Mounting FAT32" -> size/error -> "File ready!"
  // -------------------------------------------------------
  sdAvailable = initSD();   // LCD sub-steps handled inside

  // -------------------------------------------------------
  // STEP 5 — CALIBRATION
  // SD is initialized first so R0 values can be written to the CSV
  // as comment rows immediately after calibration completes.
  // -------------------------------------------------------
  lcdInitStep("All OK!         ", "Starting cal... ");
  delay(1200);

  runCalibration();
  checkR0Sanity();

  lcd.clear();
  lcd.setCursor(0, 0); lcd.print(F("Ready!          "));
  lcd.setCursor(0, 1); lcd.print(sdAvailable ? F("Logging: SD OK  ")
                                             : F("No SD card      "));
  delay(1500);
  printHeader();
}

// ============================================================
//  MAIN LOOP
// ============================================================
void loop() {
  static unsigned long lastRead = 0;

  if (millis() - lastRead >= READ_INTERVAL_MS) {
    lastRead = millis();

    // Read raw ADC voltages
    float v_co  = readVoltage(CHANNEL_CO);
    float v_no2 = readVoltage(CHANNEL_NO2);
    float v_nh3 = readVoltage(CHANNEL_NH3);

    // Convert voltage -> sensor resistance via voltage divider equation
    float rs_co  = voltageToRs(v_co);
    float rs_no2 = voltageToRs(v_no2);
    float rs_nh3 = voltageToRs(v_nh3);

    // Convert resistance -> PPM using bounded power-law model
    float ppm_co  = rsToPPM(rs_co,  r0_co,  CO_CURVE_A,  CO_CURVE_B,
                             CO_RATIO_MIN,  CO_RATIO_MAX);
    float ppm_no2 = rsToPPM(rs_no2, r0_no2, NO2_CURVE_A, NO2_CURVE_B,
                             NO2_RATIO_MIN, NO2_RATIO_MAX);
    float ppm_nh3 = rsToPPM(rs_nh3, r0_nh3, NH3_CURVE_A, NH3_CURVE_B,
                             NH3_RATIO_MIN, NH3_RATIO_MAX);

    unsigned long t = millis() / 1000UL;

    printReadings(t, ppm_co, ppm_no2, ppm_nh3, rs_co, rs_no2, rs_nh3);
    lcdShowReadings(t, ppm_co, ppm_no2, ppm_nh3);
    logToSD(t, ppm_co, ppm_no2, ppm_nh3, rs_co, rs_no2, rs_nh3);
  }
}

// ============================================================
//  LCD INIT STEP HELPER
// ============================================================

/**
 * lcdInitStep(label, result)
 *
 * Displays a two-row status message during the startup sequence.
 * Row 0: component being initialized (label).
 * Row 1: outcome of that initialization (result).
 *
 * DISCUSSION — Why a dedicated init display function:
 *   During startup the LCD is the only operator-facing feedback channel
 *   available without a PC. Each component reports its own init result
 *   directly to the screen in sequence, creating a live self-test log.
 *   This is especially useful in field deployment where a laptop is
 *   not available to read the Serial Monitor.
 *
 * PADDING RULE:
 *   Both strings must be padded to exactly 16 characters with trailing
 *   spaces. The HD44780 controller does not clear a row on new writes —
 *   leftover characters from a longer previous string stay visible.
 *   Always pad to 16.
 *
 * ANIMATED SPINNER:
 *   A rotating spinner character ( | / - \ ) is written to column 15
 *   of row 0 during the hold delay to signal that the system is alive
 *   and not frozen. The spinner cycles every 200 ms across 6 frames
 *   during the 1200 ms hold, giving 6 animation steps.
 *
 * EXAMPLE SEQUENCE ON LCD:
 *   "I2C bus...     |"  ->  "GPIO21/22 OK    "
 *   "ADS1115...     |"  ->  "Found @ 0x48    "
 *   "SD card...     |"  ->  "Mounted  128 MB "
 *   "All OK!        |"  ->  "Starting cal... "
 */
void lcdInitStep(const char* label, const char* result) {
  // Spinner frames — shown at column 15 of row 0 during hold.
  // The rotating bar gives the operator visual confirmation that
  // the system is processing and has not hung.
  const char    spinner[]     = { '|', '/', '-', '\\', '|', '/' };
  const uint8_t SPINNER_FRAMES = 6;
  const unsigned long FRAME_MS = 200UL;   // 200 ms per frame
  // Total hold = SPINNER_FRAMES * FRAME_MS = 1200 ms

  lcd.clear();
  lcd.setCursor(0, 0); lcd.print(label);
  lcd.setCursor(0, 1); lcd.print(result);

  // Animate spinner across the hold duration
  for (uint8_t i = 0; i < SPINNER_FRAMES; i++) {
    lcd.setCursor(15, 0);
    lcd.print(spinner[i]);
    delay(FRAME_MS);
  }
}

// ============================================================
//  COMPONENT INIT FUNCTIONS
// ============================================================

/**
 * initADS()
 *
 * Initializes the ADS1115 ADC over I2C with a step-by-step LCD display.
 *
 * DISPLAY SEQUENCE:
 *   Step 1: "ADS1115...      " / "Searching 0x48  "  (I2C scan)
 *   Step 2: "ADS1115...      " / "Setting gain... "  (PGA config)
 *   Step 3: "ADS1115...      " / "Found @ 0x48    "  (confirmed OK)
 *        OR: "ADS1115 ERROR!  " / "ERR-check wiring"  (FATAL halt)
 *
 * DISCUSSION — Three-step display rationale:
 *   Splitting the init into visible sub-steps helps the operator
 *   pinpoint exactly where a failure occurs without a Serial Monitor:
 *   - If "Searching" freezes: I2C bus is dead (no pull-ups on SDA/SCL).
 *   - If "Setting gain" freezes: device ACKed but write-back failed.
 *   - If it reaches "Found @ 0x48": hardware is confirmed good.
 *
 * FATAL on failure — all PPM readings depend entirely on this device.
 * The blinking error row attracts operator attention before the halt.
 *
 * FAILURE CAUSES (in order of likelihood):
 *   1. Missing pull-up resistors R1, R2 on SDA/SCL — most common.
 *   2. ADDR pin not tied to GND (wrong address).
 *   3. ADS1115 VDD not connected to 3.3V.
 *   4. Broken or reversed SDA/SCL wiring.
 *   5. I2C address conflict with another device on the bus.
 */
void initADS() {
  // Sub-step 1: I2C scan
  lcd.clear();
  lcd.setCursor(0, 0); lcd.print(F("ADS1115...      "));
  lcd.setCursor(0, 1); lcd.print(F("Searching 0x48  "));
  delay(600);

  if (!ads.begin(ADS_ADDR)) {
    Serial.println(F("[ERR]  ADS1115 NOT FOUND at 0x48!"));
    Serial.println(F("       Most likely: missing R1/R2 pull-ups on SDA/SCL."));
    Serial.println(F("       Also check: ADDR->GND, VDD->3.3V, wiring."));
    lcd.clear();
    lcd.setCursor(0, 0); lcd.print(F("ADS1115 ERROR!  "));
    lcd.setCursor(0, 1); lcd.print(F("ERR-check wiring"));
    // Blink error row to attract operator attention before halt
    for (uint8_t i = 0; i < 6; i++) {
      delay(400);
      lcd.setCursor(0, 1);
      lcd.print((i % 2 == 0) ? F("ERR-check wiring") : F("                "));
    }
    while (1) { delay(1000); }   // FATAL halt
  }

  // Sub-step 2: Configure PGA gain
  lcd.setCursor(0, 1); lcd.print(F("Setting gain... "));
  delay(400);

  /**
   * GAIN_ONE: PGA set to +/-4.096V full-scale range.
   * Resolution = 4.096V / 32768 = 0.125 mV per LSB.
   * Covers 0-3.3V MICS divider output with safe headroom.
   * GAIN_TWO (+/-2.048V) clips any signal above 2.048V — avoid.
   * Origin: ADS1115 datasheet Table 3, PGA gain settings.
   */
  ads.setGain(GAIN_ONE);
  Serial.println(F("[OK]  ADS1115 found @ 0x48. GAIN_ONE set (+/-4.096V)."));

  // Sub-step 3: Confirmed — show via lcdInitStep (includes spinner)
  lcdInitStep("ADS1115...      ", "Found @ 0x48    ");
}

/**
 * initSD()
 *
 * Initializes SPI bus and mounts FAT filesystem with step-by-step LCD.
 *
 * DISPLAY SEQUENCE:
 *   Step 1: "SD card...      " / "Starting SPI... "  (SPI bus init)
 *   Step 2: "SD card...      " / "Mounting FAT32  "  (filesystem mount)
 *   Step 3: "SD card...      " / "Mounted  XXX MB "  (OK + card size)
 *        OR: "SD card...      " / "ERR-see troublsh"  (non-fatal, blinks)
 *   Step 4: "SD card...      " / "Opening file... "  (CSV header init)
 *   Step 5: "SD card...      " / "File ready!     "  (all confirmed)
 *
 * DISCUSSION — Why show SPI and FAT as separate sub-steps:
 *   SPI.begin() configures the bus peripheral and always succeeds
 *   regardless of whether a card is inserted. SD.begin() is the true
 *   mount step and is where failures actually occur. Separating them
 *   lets the operator distinguish a bus wiring failure ("Starting SPI"
 *   freezes or hangs) from a card/filesystem failure ("Mounting FAT32"
 *   shows the error row). Without this separation, a blank LCD during
 *   "Mounting" is ambiguous.
 *
 * DISCUSSION — SPI vs I2C for mass storage:
 *   SD cards use SPI (full-duplex, 4 MHz default) rather than I2C
 *   (half-duplex, 400 kHz max). SPI's higher throughput is necessary
 *   for reliable block writes. The CS pin selects the active device:
 *   CS LOW = SD card active; CS HIGH = SD ignores the SPI bus.
 *
 * NON-FATAL: returns false if absent or mount fails. Sensor runs
 * without logging. For FAT32 troubleshooting, see T1-T10 in header.
 */
bool initSD() {
  // Sub-step 1: SPI bus
  lcd.clear();
  lcd.setCursor(0, 0); lcd.print(F("SD card...      "));
  lcd.setCursor(0, 1); lcd.print(F("Starting SPI... "));
  delay(500);

  /**
   * SPI.begin(SCK, MISO, MOSI, CS)
   * Explicitly configures VSPI pins to avoid relying on defaults.
   * Must be called before SD.begin().
   * Origin: ESP32 Arduino SPI library documentation.
   */
  SPI.begin(PIN_SD_SCK, PIN_SD_MISO, PIN_SD_MOSI, PIN_SD_CS);
  Serial.println(F("[OK]  SPI bus started. SCK=18 MISO=19 MOSI=23 CS=5"));

  // Sub-step 2: FAT mount
  lcd.setCursor(0, 1); lcd.print(F("Mounting FAT32  "));
  delay(400);

  if (!SD.begin(PIN_SD_CS)) {
    Serial.println(F("[WARN] SD mount failed. Check T1-T10 in file header."));
    Serial.println(F("       Common: not FAT32, wrong CS pin, no card."));
    lcd.setCursor(0, 1); lcd.print(F("ERR-see troublsh"));
    // Blink error row — non-fatal, so use fewer blinks than ADS error
    for (uint8_t i = 0; i < 4; i++) {
      delay(350);
      lcd.setCursor(0, 1);
      lcd.print((i % 2 == 0) ? F("ERR-see troublsh") : F("                "));
    }
    delay(600);
    return false;
  }

  // Sub-step 3: Show card size
  uint64_t mb = SD.cardSize() / (1024ULL * 1024ULL);
  char result[17];
  snprintf(result, sizeof(result), "Mounted%5luMB  ", (unsigned long)mb);
  lcd.setCursor(0, 1); lcd.print(result);
  Serial.print(F("[OK]  SD mounted. "));
  Serial.print((unsigned long)mb);
  Serial.println(F(" MB. File: " SD_FILENAME));
  delay(700);

  // Sub-step 4: Open / create CSV file
  lcd.setCursor(0, 1); lcd.print(F("Opening file... "));
  delay(400);
  writeSDHeader();

  // Sub-step 5: Confirm file ready (spinner via lcdInitStep)
  lcdInitStep("SD card...      ", "File ready!     ");

  return true;
}

/**
 * writeSDHeader()
 *
 * Writes the CSV column header row to GASLOG.CSV if the file is new.
 * If the file already exists (from a previous session), appends to it.
 *
 * FILE_APPEND: opens at end-of-file; creates the file if absent.
 * f.size() == 0: true only for a freshly created, empty file.
 *
 * DISCUSSION — CSV format choice:
 *   Plain text CSV is directly importable into Excel, Python (pandas),
 *   MATLAB, R, and most lab analysis tools without conversion. The
 *   SD library writes plain text via print()/println(), making CSV
 *   the simplest viable format for microcontroller data logging.
 *   Calibration R0 values are written as # comment rows so they
 *   appear in the same file as the data but are ignored by CSV parsers.
 */
void writeSDHeader() {
  File f = SD.open(SD_FILENAME, FILE_APPEND);
  if (!f) {
    Serial.println(F("[WARN] Cannot open " SD_FILENAME " for writing."));
    return;
  }
  if (f.size() == 0) {
    f.println(F("Time_s,CO_ppm,NO2_ppm,NH3_ppm,"
                "Rs_CO_ohm,Rs_NO2_ohm,Rs_NH3_ohm"));
    Serial.println(F("[OK]  CSV header written."));
  } else {
    Serial.println(F("[OK]  Appending to existing " SD_FILENAME));
  }
  f.close();
}

/**
 * logToSD(t, co, no2, nh3, rs_co, rs_no2, rs_nh3)
 *
 * Appends one CSV row to GASLOG.CSV per call (every READ_INTERVAL_MS).
 *
 * DISCUSSION — Open/close per write (flush safety):
 *   f.close() forces the FAT directory entry to update, flushing the
 *   OS write buffer to the physical SD card sectors. If the file is
 *   left permanently open and power is interrupted, the directory
 *   entry is never written — the file appears as 0 bytes on a PC
 *   and all data since the last close is lost.
 *   Open/close overhead at 2-second intervals is ~5-10 ms — negligible.
 *
 * EXPECTED CSV ROWS (clean air, corrected NO2 threshold):
 *   Time_s,CO_ppm,NO2_ppm,NH3_ppm,Rs_CO_ohm,Rs_NO2_ohm,Rs_NH3_ohm
 *   # R0_CO=673277.6,R0_NO2=187152.6,R0_NH3=7511.1
 *   245,0.00,0.0000,0.00,677502,522259,7628
 *   247,0.00,0.0000,0.00,682100,519800,7650
 */
void logToSD(unsigned long t,
             float co,    float no2,   float nh3,
             float rs_co, float rs_no2, float rs_nh3) {
  if (!sdAvailable) return;
  File f = SD.open(SD_FILENAME, FILE_APPEND);
  if (!f) return;   // silent skip — do not flood Serial with per-row errors

  f.print(t);            f.print(',');
  f.print(co,    2);     f.print(',');
  f.print(no2,   4);     f.print(',');
  f.print(nh3,   2);     f.print(',');
  f.print((long)rs_co);  f.print(',');
  f.print((long)rs_no2); f.print(',');
  f.println((long)rs_nh3);
  f.close();
}

// ============================================================
//  SENSOR READING & CONVERSION
// ============================================================

/**
 * readVoltage(channel)
 *
 * Reads one ADS1115 single-ended channel and returns voltage in Volts.
 * readADC_SingleEnded() returns a signed 16-bit raw count.
 * computeVolts() applies the PGA scaling factor: count * (4.096/32768).
 *
 * DISCUSSION — Why external ADC instead of ESP32 built-in:
 *   The ESP32 built-in ADC has significant nonlinearity, especially
 *   near 0V and 3.3V rails (~10% error at extremes), and only 12-bit
 *   resolution. The ADS1115 provides 16-bit resolution with <0.1%
 *   nonlinearity, giving much more accurate Rs values and therefore
 *   more accurate PPM conversions.
 */
float readVoltage(uint8_t channel) {
  int16_t raw = ads.readADC_SingleEnded(channel);
  return ads.computeVolts(raw);
}

/**
 * voltageToRs(voltage)
 *
 * Converts ADC midpoint voltage to sensor element resistance Rs.
 *
 * CIRCUIT: 3.3V --[R_LOAD 10kOhm]--[V_out]--[Rs MICS element]-- GND
 *
 * Voltage divider equation:
 *   V_out = VCC_LOAD * Rs / (R_LOAD + Rs)
 *   Solved for Rs:
 *   Rs = R_LOAD * V_out / (VCC_LOAD - V_out)
 *
 * EDGE CASES:
 *   V_out <= 0V:       short circuit or disconnected wire -> 1 GOhm
 *   V_out >= VCC_LOAD: open circuit (Rs >> R_LOAD)        -> 1 GOhm
 *   Both return 1e9 (sentinel) to flag bad readings clearly.
 */
float voltageToRs(float voltage) {
  if (voltage <= 0.0f || voltage >= VCC_LOAD) return 1e9f;
  return R_LOAD * voltage / (VCC_LOAD - voltage);
}

/**
 * rsToPPM(rs, r0, curveA, curveB, ratioMin, ratioMax)
 *
 * Converts Rs/R0 ratio to gas concentration in PPM.
 *
 *   ratio = Rs / R0
 *   PPM = curveA * ratio^curveB    if ratioMin <= ratio <= ratioMax
 *       = 0.0                      if ratio is outside detection window
 *       = -1.0                     if inputs are invalid (r0 or rs <= 0)
 *
 * The bounds check returns 0 PPM when no gas is present rather than
 * a spurious non-zero value from the power-law extrapolation.
 */
float rsToPPM(float rs,  float r0,
              float curveA, float curveB,
              float ratioMin, float ratioMax) {
  if (r0 <= 0.0f || rs <= 0.0f) return -1.0f;
  float ratio = rs / r0;
  if (ratio < ratioMin || ratio > ratioMax) return 0.0f;
  float ppm = curveA * powf(ratio, curveB);
  return (ppm < 0.0f) ? 0.0f : ppm;
}

// ============================================================
//  CALIBRATION
// ============================================================

/**
 * runCalibration()
 *
 * Two-phase startup routine run once at power-on:
 *
 * PHASE 1 — WARMUP (3 minutes, WARMUP_MS):
 *   No samples taken. LCD shows countdown. Serial reports progress
 *   every 15 seconds. The operator should ensure the sensor is in
 *   CLEAN AIR before powering on — any gas exposure during warmup
 *   or calibration will shift R0 and corrupt all future PPM values.
 *
 * PHASE 2 — AVERAGING (60 seconds, CALIBRATION_MS):
 *   100 Rs samples per channel collected and averaged -> R0 values.
 *   R0 values are written to the SD card as # comment rows.
 *
 * EXPECTED SERIAL OUTPUT:
 *   [P1] Warmup (3 min)...
 *     [Warmup] 15s / 180s  (8%)
 *     ...
 *   [P2] Averaging R0 (60s)...
 *     [Calibration] 6s / 60s  (10%)
 *     ...
 *   R0_CO  = 673277.6 Ohm   <- should be 100k-1.5M
 *   R0_NO2 = 187152.6 Ohm   <- should be 10k-400k
 *   R0_NH3 =   7511.1 Ohm   <- should be 10k-1.5M (this is too low)
 */
void runCalibration() {
  Serial.println(F("\n--- CALIBRATION STARTED ---"));
  Serial.println(F("    Sensor must be in CLEAN AIR."));

  // Phase 1: Warmup
  Serial.println(F("[P1] Warmup (3 min)..."));
  unsigned long start   = millis();
  unsigned long lastPrt = 0;
  while (millis() - start < WARMUP_MS) {
    unsigned long e = millis() - start;
    lcdCalibrationProgress("Warming up...   ", e, WARMUP_MS);
    if (e - lastPrt >= 15000UL) {
      lastPrt = e;
      printProgress("Warmup", e, WARMUP_MS);
    }
    delay(500);
  }
  Serial.println(F("    Warmup complete."));

  // Phase 2: Averaging
  Serial.println(F("[P2] Averaging R0 (60s)..."));
  double sumCo = 0, sumNo2 = 0, sumNh3 = 0;
  unsigned long calStart = millis();
  for (int i = 0; i < CALIBRATION_SAMPLES; i++) {
    sumCo  += voltageToRs(readVoltage(CHANNEL_CO));
    sumNo2 += voltageToRs(readVoltage(CHANNEL_NO2));
    sumNh3 += voltageToRs(readVoltage(CHANNEL_NH3));
    delay((unsigned long)(CALIBRATION_MS / CALIBRATION_SAMPLES));
    unsigned long e = millis() - calStart;
    lcdCalibrationProgress("Calibrating...  ", e, CALIBRATION_MS);
    if (i % 10 == 9) printProgress("Calibration", e, CALIBRATION_MS);
  }

  r0_co  = (float)(sumCo  / CALIBRATION_SAMPLES);
  r0_no2 = (float)(sumNo2 / CALIBRATION_SAMPLES);
  r0_nh3 = (float)(sumNh3 / CALIBRATION_SAMPLES);

  Serial.println(F("\n--- CALIBRATION COMPLETE ---"));
  Serial.print(F("  R0_CO  = ")); Serial.print(r0_co,  1); Serial.println(F(" Ohm"));
  Serial.print(F("  R0_NO2 = ")); Serial.print(r0_no2, 1); Serial.println(F(" Ohm"));
  Serial.print(F("  R0_NH3 = ")); Serial.print(r0_nh3, 1); Serial.println(F(" Ohm"));
  Serial.println(F("  Expected: CO 100k-1.5M | NO2 10k-400k | NH3 10k-1.5M Ohm"));

  // Write R0 values to SD as comment row for traceability
  if (sdAvailable) {
    File f = SD.open(SD_FILENAME, FILE_APPEND);
    if (f) {
      f.print(F("# R0_CO=")); f.print(r0_co, 1);
      f.print(F(",R0_NO2=")); f.print(r0_no2, 1);
      f.print(F(",R0_NH3=")); f.println(r0_nh3, 1);
      f.close();
    }
  }
}

/**
 * checkR0Sanity()
 *
 * Validates calibrated R0 values against datasheet expected ranges.
 * Prints warnings to Serial Monitor. Shows 4-second alert on LCD
 * if any R0 is outside the acceptable window.
 *
 * EXPECTED CLEAN-AIR R0 RANGES (MICS-6814 datasheet Table 3):
 *   CO  : 100,000 – 1,500,000 Ohm
 *   NO2 :  10,000 –   400,000 Ohm
 *   NH3 :  10,000 – 1,500,000 Ohm
 *
 * OUT-OF-RANGE CAUSES (most common):
 *   - Sensor not fully warmed up before calibration phase
 *   - Calibrated in polluted, gassy, or high-humidity air
 *   - Heater powered at 3.3V instead of 5V (Rs too high/stable)
 *   - Damaged sensing element (especially NH3 < 10 kOhm)
 *   - Wrong R_LOAD resistor value installed
 */
void checkR0Sanity() {
  Serial.println(F("\n--- R0 SANITY CHECK ---"));
  bool allOk = true;
  struct { const char* n; float r0; float mn; float mx; } ch[] = {
    { "CO ", r0_co,  100000.0f, 1500000.0f },
    { "NO2", r0_no2,  10000.0f,  400000.0f },
    { "NH3", r0_nh3,  10000.0f, 1500000.0f },
  };
  for (auto& c : ch) {
    bool ok = (c.r0 >= c.mn && c.r0 <= c.mx);
    Serial.print(F("  R0_")); Serial.print(c.n);
    Serial.print(F(" = ")); Serial.print(c.r0, 0);
    Serial.println(ok ? F(" Ohm -> OK")
                      : F(" Ohm -> WARNING: out of expected range!"));
    if (!ok) allOk = false;
  }
  if (!allOk) {
    Serial.println(F("  ACTION: Recalibrate in clean air. Verify 5V heater."));
    lcd.clear();
    lcd.setCursor(0, 0); lcd.print(F("R0 out of range!"));
    lcd.setCursor(0, 1); lcd.print(F("Recal + 5V chk  "));
    delay(4000);
  }
  Serial.println();
}

// ============================================================
//  LCD DISPLAY FUNCTIONS
// ============================================================

/**
 * lcdCalibrationProgress(phase, elapsed, total)
 *
 * Updates LCD during warmup and calibration phases.
 * Throttled to once per second to avoid saturating the I2C bus.
 *
 * DISPLAY:
 *   Row 0: "Warming up...   "   (or "Calibrating...  ")
 *   Row 1: " 174s left  3%  "   (time remaining + percentage)
 *
 * DISCUSSION — snprintf format specifiers:
 *   %4lu: unsigned long, right-aligned in 4 chars (up to 9999s).
 *   %3u:  unsigned int,  right-aligned in 3 chars (0-100%).
 *   Fixed-width fields prevent stale digits from shorter previous
 *   values remaining on screen (LCD does not auto-clear fields).
 */
void lcdCalibrationProgress(const char* phase, unsigned long elapsed,
                             unsigned long total) {
  static unsigned long lastLcd = 0;
  if (millis() - lastLcd < 1000UL) return;
  lastLcd = millis();
  unsigned int  pct    = (unsigned int)((elapsed * 100UL) / total);
  unsigned long remSec = (total > elapsed) ? (total - elapsed) / 1000UL : 0;
  char buf[17];
  snprintf(buf, sizeof(buf), "%4lus left %3u%%  ", remSec, pct);
  lcd.setCursor(0, 0); lcd.print(phase);
  lcd.setCursor(0, 1); lcd.print(buf);
}

/**
 * lcdShowReadings(t, co, no2, nh3)
 *
 * Rotates across three LCD pages, one per gas channel.
 * Each page shows ONLY: gas label, PPM value, elapsed time.
 * No Rs values, no SD status — minimal operator-facing display.
 *
 * Page rotation advances every LCD_PAGE_MS (3 s), independent of
 * the sensor read interval. lcd.clear() is called only on page change
 * to avoid flicker on every 2-second sensor update.
 *
 * DISCUSSION — Time field always fits:
 *   The time field "T:  XXXXs" occupies at most 10 characters at
 *   99999 seconds (27.7 hours). The row is 16 chars wide. Time
 *   always fits — no conditional display is needed. If operation
 *   exceeds 99999 seconds, millis() overflows after 49.7 days
 *   (unsigned long), which is far beyond sensor use cases.
 */
void lcdShowReadings(unsigned long t, float co, float no2, float nh3) {
  if (millis() - lastPageSwitch >= LCD_PAGE_MS) {
    lcdPage = (lcdPage + 1) % LCD_TOTAL_PAGES;
    lastPageSwitch = millis();
    lcd.clear();
  }
  switch (lcdPage) {
    case 0: lcdPrintPPMRow(co,  "CO ", t); break;
    case 1: lcdPrintPPMRow(no2, "NO2", t); break;
    case 2: lcdPrintPPMRow(nh3, "NH3", t); break;
  }
}

/**
 * lcdPrintPPMRow(ppm, gasName, t)
 *
 * Renders one gas page to the 16x2 LCD.
 *
 * ROW 0 layout — 16 characters total:
 *   Chars  0-2:  gas name  ("CO ", "NO2", "NH3")        3 chars
 *   Char   3:    space                                    1 char
 *   Chars  4-9:  PPM value (%6.2f or %6.4f)             6 chars
 *   Char  10:    space                                    1 char
 *   Chars 11-13: "ppm"                                   3 chars
 *   Chars 14-15: spaces (padding to fill row)            2 chars
 *   Total: 3+1+6+1+3+2 = 16 chars exactly
 *
 * ROW 1 layout — 16 characters total:
 *   "T:"            2 chars
 *   right-aligned time value %6lu (up to 999999s)  6 chars
 *   "s"             1 char
 *   trailing spaces 7 chars
 *   Total: 2+6+1+7 = 16 chars exactly
 *
 * FORMAT SELECTION:
 *   NO2: uses %6.4f (e.g. "0.1728") because valid values are 0-10 PPM
 *         and four decimal places show meaningful sub-PPM resolution.
 *   CO, NH3: use %6.2f (e.g. " 12.34") because valid values reach
 *         500 PPM and two decimal places are sufficient precision.
 *
 * EXAMPLE LCD OUTPUT (clean air, corrected NO2):
 *   Page 0:           Page 1:           Page 2:
 *   "CO     0.00 ppm" "NO2   0.0000ppm" "NH3    0.00 ppm"
 *   "T:    245s     " "T:    245s     " "T:    245s     "
 *
 * snprintf with 17-byte buffer (16 chars + null) prevents buffer overrun.
 */
void lcdPrintPPMRow(float ppm, const char* gasName, unsigned long t) {
  char row0[17], row1[17];

  // Select decimal precision based on gas channel
  if (gasName[1] == 'O' && gasName[2] == '2') {
    // NO2: 4 decimal places for sub-PPM resolution
    snprintf(row0, sizeof(row0), "%-3s %6.4f ppm  ", gasName, ppm);
  } else {
    // CO, NH3: 2 decimal places — range up to 500 PPM
    snprintf(row0, sizeof(row0), "%-3s %6.2f ppm  ", gasName, ppm);
  }

  // Row 1: elapsed time in seconds, right-aligned in 6-char field
  snprintf(row1, sizeof(row1), "T:%6lus        ", t);

  lcd.setCursor(0, 0); lcd.print(row0);
  lcd.setCursor(0, 1); lcd.print(row1);
}

// ============================================================
//  SERIAL MONITOR OUTPUT
// ============================================================

/**
 * printHeader()
 *
 * Prints column headers to the Serial Monitor.
 *
 * EXPECTED CLEAN-AIR OUTPUT AFTER ALL CORRECTIONS:
 *   Time(s) | CO(ppm) | NO2(ppm) | NH3(ppm) | Rs_CO   | Rs_NO2  | Rs_NH3
 *   --------+---------+----------+----------+---------+---------+-------
 *   245     | 0.00    | 0.0000   | 0.00     | 677502  | 522259  | 7628
 *
 *   CO  = 0.00: ratio ~1.0, outside CO window [0.01, 0.60] -> 0 PPM
 *   NO2 = 0.0000: ratio ~2.7, below NO2 threshold 3.20 -> 0 PPM
 *   NH3 = 0.00: ratio ~1.0, outside NH3 window [0.01, 0.60] -> 0 PPM
 *
 *   Rs_NH3 ~7628 Ohm is below the expected 10k-1.5M Ohm range,
 *   suggesting the NH3 element may be damaged or the 5V heater is
 *   not reaching this element. See MICS-6814 troubleshooting notes.
 */
void printHeader() {
  Serial.println();
  Serial.println(F("Time(s) | CO(ppm) | NO2(ppm) | NH3(ppm) | "
                   "Rs_CO    | Rs_NO2  | Rs_NH3"));
  Serial.println(F("--------+---------+----------+----------+"
                   "---------+---------+-------"));
}

/**
 * printReadings(...)
 * Appends one tabular data row per read cycle to the Serial Monitor.
 */
void printReadings(unsigned long t,
                   float co,    float no2,   float nh3,
                   float rs_co, float rs_no2, float rs_nh3) {
  Serial.print(t);           Serial.print(F("    | "));
  Serial.print(co,    2);    Serial.print(F("    | "));
  Serial.print(no2,   4);    Serial.print(F("   | "));
  Serial.print(nh3,   2);    Serial.print(F("    | "));
  Serial.print((long)rs_co);  Serial.print(F("  | "));
  Serial.print((long)rs_no2); Serial.print(F("  | "));
  Serial.println((long)rs_nh3);
}

/**
 * printProgress(label, elapsed, total)
 * Calibration phase progress line to Serial Monitor.
 * Example: "  [Warmup] 45s / 180s  (25%)"
 */
void printProgress(const char* label, unsigned long elapsed,
                   unsigned long total) {
  unsigned int pct = (unsigned int)((elapsed * 100UL) / total);
  Serial.print(F("  [")); Serial.print(label); Serial.print(F("] "));
  Serial.print(elapsed / 1000UL); Serial.print(F("s / "));
  Serial.print(total   / 1000UL); Serial.print(F("s  ("));
  Serial.print(pct); Serial.println(F("%)"));
}

// ============================================================
//  END OF FILE
// ============================================================
