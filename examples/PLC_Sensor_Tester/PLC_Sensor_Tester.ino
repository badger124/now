/**
 ******************************************************************************
 * @file     PLC_Sensor_Tester.ino
 * @brief    24V PLC Sensor Tester — LILYGO T-Display-S3 (ESP32-S3)
 *
 * Hardware
 *   MCU      : LILYGO T-Display-S3 (ESP32-S3)
 *   Display  : 1.9" ST7789  170×320  (built-in, SPI)
 *   Boost    : MT3608  5V → 24V
 *   Current  : INA219 × 2  (I2C  SDA=43  SCL=44)
 *   Signal   : PC817 optocoupler × 2  (PNP → GPIO1, NPN → GPIO2)
 *   Button   : GPIO0  (boot / mode)
 *
 * Libraries required (install via Arduino Library Manager)
 *   - TFT_eSPI        — configure with User_Setup.h (see companion file)
 *   - Adafruit_INA219
 *   - Wire            (built-in ESP32 core)
 *
 * Modes (press BTN0 to cycle)
 *   0 – Main overview  : both channels + signal state
 *   1 – CH1 detail     : INA219 #1 large-number readout + bar graph
 *   2 – CH2 detail     : INA219 #2 large-number readout + bar graph
 *   3 – Signal detail  : PNP / NPN full-screen state indicator
 ******************************************************************************
 */

#include <TFT_eSPI.h>
#include <Wire.h>
#include <Adafruit_INA219.h>

// ── Pin Definitions ─────────────────────────────────────────────────────────
#define PIN_SDA        43   // I2C data   (INA219 × 2)
#define PIN_SCL        44   // I2C clock  (INA219 × 2)
#define PIN_OPTO_PNP    1   // PC817 output — LOW when PNP sensor is active
#define PIN_OPTO_NPN    2   // PC817 output — LOW when NPN sensor is active
#define PIN_BTN_MODE    0   // Active-LOW boot/mode button
#define PIN_TFT_BL     15   // TFT backlight (active HIGH)

// ── INA219 I2C Addresses ────────────────────────────────────────────────────
#define INA219_ADDR1   0x40   // CH1 — ADDR pin GND
#define INA219_ADDR2   0x41   // CH2 — ADDR pin VS

// ── Display Dimensions (portrait) ───────────────────────────────────────────
#define SCR_W  170
#define SCR_H  320

// ── Application Modes ───────────────────────────────────────────────────────
enum AppMode : uint8_t {
  MODE_MAIN   = 0,
  MODE_CH1    = 1,
  MODE_CH2    = 2,
  MODE_SIGNAL = 3,
  MODE_COUNT  = 4
};

// ── Color Palette (RGB565) ───────────────────────────────────────────────────
#define COL_BG       TFT_BLACK
#define COL_HDR_MAIN 0x0833   // dark navy
#define COL_HDR_CH   0x0390   // dark teal
#define COL_HDR_SIG  0x0340   // dark green
#define COL_LABEL    TFT_CYAN
#define COL_UNIT     TFT_LIGHTGREY
#define COL_OK       TFT_GREEN
#define COL_WARN     TFT_YELLOW
#define COL_ERR      TFT_RED
#define COL_ON_BG    0x0460   // dark green background (signal ON)
#define COL_OFF_BG   0x6000   // dark red  background (signal OFF)
#define COL_GREY     0x4208   // dim grey for footer text

// ── Thresholds ──────────────────────────────────────────────────────────────
#define V_NOMINAL    24.0f
#define V_WARN_LOW   21.6f    // −10 %
#define V_WARN_HIGH  26.4f    // +10 %
#define I_WARN_MA   500.0f    // current warning level
#define I_MAX_MA   2000.0f    // full-scale for bar graph (INA219 32V/2A cal)

// ── Update Rate ─────────────────────────────────────────────────────────────
#define UPDATE_MS  250u

// ── Global Objects ──────────────────────────────────────────────────────────
TFT_eSPI         tft;
Adafruit_INA219  ina1(INA219_ADDR1);
Adafruit_INA219  ina2(INA219_ADDR2);

// ── State ────────────────────────────────────────────────────────────────────
AppMode mode         = MODE_MAIN;
bool    ina1_ok      = false;
bool    ina2_ok      = false;
bool    needRedraw   = true;

// INA219 readings
float v1 = 0, i1 = 0, p1 = 0, sh1 = 0;
float v2 = 0, i2 = 0, p2 = 0, sh2 = 0;

// Optocoupler states
bool pnp_on = false;
bool npn_on = false;

// Button debounce
bool          lastBtnState = HIGH;
unsigned long lastBtnMs    = 0;

// Update timer
unsigned long lastUpdateMs = 0;

// ── Colour Helpers ───────────────────────────────────────────────────────────
uint16_t voltColor(float v) {
  if (v < V_WARN_LOW || v > V_WARN_HIGH) return COL_ERR;
  if (v < 22.8f || v > 25.2f)            return COL_WARN;
  return COL_OK;
}

uint16_t currColor(float mA) {
  if (mA < 0) mA = -mA;               // handle small negative INA offsets
  if (mA > I_WARN_MA * 2) return COL_ERR;
  if (mA > I_WARN_MA)     return COL_WARN;
  return COL_OK;
}

// ── Drawing Primitives ───────────────────────────────────────────────────────

// Horizontal progress bar
void drawBar(int x, int y, int w, int h, float frac, uint16_t col) {
  frac = constrain(frac, 0.0f, 1.0f);
  int filled = (int)(frac * w);
  tft.fillRect(x, y, filled, h, col);
  if (filled < w)
    tft.fillRect(x + filled, y, w - filled, h, 0x2104); // dark grey
}

// Section header bar
void drawSectionBar(int y, const char *label, uint16_t bg) {
  tft.fillRect(0, y, SCR_W, 14, bg);
  tft.setTextColor(TFT_WHITE, bg);
  tft.setTextSize(1);
  tft.setTextDatum(ML_DATUM);
  tft.drawString(label, 4, y + 7);
}

// Header strip with mode dots
void drawHeader(const char *title, uint16_t bg) {
  tft.fillRect(0, 0, SCR_W, 22, bg);
  tft.setTextColor(TFT_WHITE, bg);
  tft.setTextSize(1);
  tft.setTextDatum(MC_DATUM);
  tft.drawString(title, SCR_W / 2, 11);

  // Dot indicators — one per mode, rightmost area
  for (int m = 0; m < MODE_COUNT; m++) {
    int dx = SCR_W - 8 - (MODE_COUNT - 1 - m) * 10;
    tft.fillCircle(dx, 11, 3, (m == (int)mode) ? TFT_WHITE : 0x4208);
  }
}

// Label + right-aligned value pair on one row
void drawRow(int y, const char *label, const char *value, uint16_t valCol) {
  tft.setTextSize(1);
  tft.setTextColor(COL_LABEL, COL_BG);
  tft.setTextDatum(TL_DATUM);
  tft.drawString(label, 6, y);

  tft.fillRect(90, y - 1, SCR_W - 94, 12, COL_BG);
  tft.setTextColor(valCol, COL_BG);
  tft.setTextDatum(TL_DATUM);
  tft.drawString(value, 90, y);
}

// ── Screen: Main Overview ────────────────────────────────────────────────────
void drawMainScreen() {
  if (needRedraw) {
    tft.fillScreen(COL_BG);
    drawHeader("24V PLC TESTER", COL_HDR_MAIN);
    drawSectionBar(25,  "  CH1  INA219 #1  (0x40)", COL_HDR_CH);
    drawSectionBar(97,  "  CH2  INA219 #2  (0x41)", COL_HDR_CH);
    drawSectionBar(169, "  SIGNAL  PC817 x2",        COL_HDR_SIG);
    tft.setTextColor(COL_GREY, COL_BG);
    tft.setTextSize(1);
    tft.setTextDatum(MC_DATUM);
    tft.drawString("BTN0: next screen", SCR_W / 2, 313);
    needRedraw = false;
  }

  char buf[24];

  // ── CH1 data ──
  if (!ina1_ok) {
    tft.fillRect(0, 42, SCR_W, 52, COL_BG);
    tft.setTextColor(COL_ERR, COL_BG);
    tft.setTextSize(1);
    tft.setTextDatum(MC_DATUM);
    tft.drawString("SENSOR NOT FOUND", SCR_W / 2, 68);
  } else {
    snprintf(buf, sizeof(buf), "%.2f V",  v1); drawRow(42, "Voltage :", buf, voltColor(v1));
    snprintf(buf, sizeof(buf), "%.1f mA", i1); drawRow(57, "Current :", buf, currColor(i1));
    snprintf(buf, sizeof(buf), "%.1f mW", p1); drawRow(72, "Power   :", buf, TFT_WHITE);
    drawBar(6, 90, SCR_W - 12, 5, (i1 < 0 ? 0 : i1) / I_MAX_MA, currColor(i1));
  }

  // ── CH2 data ──
  if (!ina2_ok) {
    tft.fillRect(0, 114, SCR_W, 52, COL_BG);
    tft.setTextColor(COL_ERR, COL_BG);
    tft.setTextSize(1);
    tft.setTextDatum(MC_DATUM);
    tft.drawString("SENSOR NOT FOUND", SCR_W / 2, 140);
  } else {
    snprintf(buf, sizeof(buf), "%.2f V",  v2); drawRow(114, "Voltage :", buf, voltColor(v2));
    snprintf(buf, sizeof(buf), "%.1f mA", i2); drawRow(129, "Current :", buf, currColor(i2));
    snprintf(buf, sizeof(buf), "%.1f mW", p2); drawRow(144, "Power   :", buf, TFT_WHITE);
    drawBar(6, 162, SCR_W - 12, 5, (i2 < 0 ? 0 : i2) / I_MAX_MA, currColor(i2));
  }

  // ── Signal indicators (side by side) ──
  // PNP
  uint16_t pnpBg = pnp_on ? COL_ON_BG : COL_OFF_BG;
  tft.fillRoundRect(4, 188, 76, 100, 6, pnpBg);
  tft.setTextColor(TFT_WHITE, pnpBg);
  tft.setTextSize(1);
  tft.setTextDatum(MC_DATUM);
  tft.drawString("PNP", 42, 205);
  tft.setTextColor(pnp_on ? COL_OK : COL_ERR, pnpBg);
  tft.setTextSize(3);
  tft.drawString(pnp_on ? "ON" : "OFF", 42, 242);

  // NPN
  uint16_t npnBg = npn_on ? COL_ON_BG : COL_OFF_BG;
  tft.fillRoundRect(88, 188, 76, 100, 6, npnBg);
  tft.setTextColor(TFT_WHITE, npnBg);
  tft.setTextSize(1);
  tft.drawString("NPN", 126, 205);
  tft.setTextColor(npn_on ? COL_OK : COL_ERR, npnBg);
  tft.setTextSize(3);
  tft.drawString(npn_on ? "ON" : "OFF", 126, 242);
}

// ── Screen: Channel Detail (CH1 or CH2) ─────────────────────────────────────
void drawChannelScreen(bool ch2) {
  float   v   = ch2 ? v2   : v1;
  float   i   = ch2 ? i2   : i1;
  float   p   = ch2 ? p2   : p1;
  float   sh  = ch2 ? sh2  : sh1;
  bool    ok  = ch2 ? ina2_ok : ina1_ok;
  uint8_t addr = ch2 ? 0x41 : 0x40;

  const char *title = ch2 ? "CH2  INA219 #2" : "CH1  INA219 #1";
  drawHeader(title, COL_HDR_CH);

  if (needRedraw) {
    tft.fillRect(0, 22, SCR_W, SCR_H - 22, COL_BG);
    needRedraw = false;
  }

  if (!ok) {
    tft.setTextColor(COL_ERR, COL_BG);
    tft.setTextSize(2);
    tft.setTextDatum(MC_DATUM);
    tft.drawString("NO SENSOR", SCR_W / 2, SCR_H / 2 - 10);
    char tmp[20];
    snprintf(tmp, sizeof(tmp), "Check I2C 0x%02X", addr);
    tft.setTextColor(COL_UNIT, COL_BG);
    tft.setTextSize(1);
    tft.drawString(tmp, SCR_W / 2, SCR_H / 2 + 18);
    return;
  }

  char buf[24];

  // ── Voltage (large) ──
  tft.setTextColor(COL_LABEL, COL_BG);
  tft.setTextSize(1);
  tft.setTextDatum(TL_DATUM);
  tft.drawString("BUS VOLTAGE", 6, 32);

  snprintf(buf, sizeof(buf), "%.2f", v);
  tft.fillRect(0, 46, SCR_W, 40, COL_BG);
  tft.setTextColor(voltColor(v), COL_BG);
  tft.setTextSize(4);
  tft.setTextDatum(TR_DATUM);
  tft.drawString(buf, SCR_W - 32, 52);
  tft.setTextColor(COL_UNIT, COL_BG);
  tft.setTextSize(2);
  tft.drawString("V", SCR_W - 4, 64);

  // Voltage bar (18–30 V window, nominal 24 V)
  float vFrac = constrain((v - 18.0f) / 12.0f, 0.0f, 1.0f);
  drawBar(6, 92, SCR_W - 12, 6, vFrac, voltColor(v));

  // ── Current (large) ──
  tft.setTextColor(COL_LABEL, COL_BG);
  tft.setTextSize(1);
  tft.setTextDatum(TL_DATUM);
  tft.drawString("CURRENT", 6, 108);

  snprintf(buf, sizeof(buf), "%.1f", i);
  tft.fillRect(0, 120, SCR_W, 40, COL_BG);
  tft.setTextColor(currColor(i), COL_BG);
  tft.setTextSize(4);
  tft.setTextDatum(TR_DATUM);
  tft.drawString(buf, SCR_W - 40, 126);
  tft.setTextColor(COL_UNIT, COL_BG);
  tft.setTextSize(2);
  tft.drawString("mA", SCR_W - 4, 138);

  // Current bar
  float iAbs = (i < 0) ? 0 : i;
  drawBar(6, 164, SCR_W - 12, 6, iAbs / I_MAX_MA, currColor(i));

  // ── Power (medium) ──
  tft.setTextColor(COL_LABEL, COL_BG);
  tft.setTextSize(1);
  tft.setTextDatum(TL_DATUM);
  tft.drawString("POWER", 6, 180);

  snprintf(buf, sizeof(buf), "%.1f mW", p);
  tft.fillRect(0, 192, SCR_W, 24, COL_BG);
  tft.setTextColor(TFT_WHITE, COL_BG);
  tft.setTextSize(2);
  tft.setTextDatum(MC_DATUM);
  tft.drawString(buf, SCR_W / 2, 204);

  // ── Shunt voltage (small) ──
  snprintf(buf, sizeof(buf), "Shunt: %.3f mV", sh);
  tft.fillRect(0, 232, SCR_W, 12, COL_BG);
  tft.setTextColor(COL_GREY, COL_BG);
  tft.setTextSize(1);
  tft.setTextDatum(TL_DATUM);
  tft.drawString(buf, 6, 234);

  // ── Footer ──
  snprintf(buf, sizeof(buf), "I2C addr: 0x%02X", addr);
  tft.fillRect(0, 304, SCR_W, 12, COL_BG);
  tft.setTextColor(COL_GREY, COL_BG);
  tft.setTextDatum(MC_DATUM);
  tft.drawString(buf, SCR_W / 2, 306);
}

// ── Screen: Signal Detail ────────────────────────────────────────────────────
void drawSignalScreen() {
  drawHeader("SIGNAL DETECT", COL_HDR_SIG);

  if (needRedraw) {
    tft.fillRect(0, 22, SCR_W, SCR_H - 22, COL_BG);
    tft.setTextColor(COL_GREY, COL_BG);
    tft.setTextSize(1);
    tft.setTextDatum(MC_DATUM);
    tft.drawString("GPIO1 / PC817", SCR_W / 2, 152);
    tft.drawString("GPIO2 / PC817", SCR_W / 2, 296);
    tft.drawString("BTN0: next screen", SCR_W / 2, 313);
    needRedraw = false;
  }

  // ── PNP block ──
  uint16_t pnpBg = pnp_on ? COL_ON_BG : COL_OFF_BG;
  tft.fillRoundRect(6, 28, SCR_W - 12, 118, 8, pnpBg);
  tft.setTextColor(TFT_WHITE, pnpBg);
  tft.setTextSize(2);
  tft.setTextDatum(MC_DATUM);
  tft.drawString("PNP SENSOR", SCR_W / 2, 52);
  tft.setTextColor(pnp_on ? COL_OK : COL_ERR, pnpBg);
  tft.setTextSize(5);
  tft.drawString(pnp_on ? "ON" : "OFF", SCR_W / 2, 106);

  // ── NPN block ──
  uint16_t npnBg = npn_on ? COL_ON_BG : COL_OFF_BG;
  tft.fillRoundRect(6, 165, SCR_W - 12, 118, 8, npnBg);
  tft.setTextColor(TFT_WHITE, npnBg);
  tft.setTextSize(2);
  tft.drawString("NPN SENSOR", SCR_W / 2, 189);
  tft.setTextColor(npn_on ? COL_OK : COL_ERR, npnBg);
  tft.setTextSize(5);
  tft.drawString(npn_on ? "ON" : "OFF", SCR_W / 2, 243);
}

// ── Setup ────────────────────────────────────────────────────────────────────
void setup() {
  Serial.begin(115200);

  // GPIO
  pinMode(PIN_BTN_MODE, INPUT_PULLUP);
  pinMode(PIN_OPTO_PNP, INPUT_PULLUP); // pull-up; PC817 pulls LOW when active
  pinMode(PIN_OPTO_NPN, INPUT_PULLUP);

  // Backlight
  pinMode(PIN_TFT_BL, OUTPUT);
  digitalWrite(PIN_TFT_BL, HIGH);

  // Display
  tft.init();
  tft.setRotation(0);     // portrait, USB at bottom
  tft.fillScreen(COL_BG);

  // Splash screen
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(TFT_WHITE, COL_BG);
  tft.setTextSize(2);
  tft.drawString("PLC TESTER", SCR_W / 2, SCR_H / 2 - 50);
  tft.setTextSize(1);
  tft.setTextColor(TFT_CYAN, COL_BG);
  tft.drawString("24V System Monitor", SCR_W / 2, SCR_H / 2 - 22);
  tft.setTextColor(COL_GREY, COL_BG);
  tft.drawString("INA219 x2  /  PC817 x2", SCR_W / 2, SCR_H / 2 - 4);
  tft.drawString("v1.0", SCR_W / 2, SCR_H / 2 + 14);

  // I2C
  Wire.begin(PIN_SDA, PIN_SCL);
  delay(50);

  // INA219 init
  ina1_ok = ina1.begin(&Wire);
  ina2_ok = ina2.begin(&Wire);

  // 32 V / 2 A calibration — suitable for 24 V PLC circuits
  if (ina1_ok) ina1.setCalibration_32V_2A();
  if (ina2_ok) ina2.setCalibration_32V_2A();

  Serial.printf("[INA219] CH1 (0x40): %s\n", ina1_ok ? "OK" : "NOT FOUND");
  Serial.printf("[INA219] CH2 (0x41): %s\n", ina2_ok ? "OK" : "NOT FOUND");

  // Show sensor status on splash
  int sy = SCR_H / 2 + 40;
  tft.setTextColor(ina1_ok ? COL_OK : COL_ERR, COL_BG);
  tft.drawString(ina1_ok ? "CH1: OK" : "CH1: NG", SCR_W / 2, sy);
  tft.setTextColor(ina2_ok ? COL_OK : COL_ERR, COL_BG);
  tft.drawString(ina2_ok ? "CH2: OK" : "CH2: NG", SCR_W / 2, sy + 16);

  delay(1500);
  needRedraw = true;
}

// ── Loop ─────────────────────────────────────────────────────────────────────
void loop() {
  unsigned long now = millis();

  // ── Button: cycle mode on falling edge ──
  bool btnNow = digitalRead(PIN_BTN_MODE);
  if (btnNow == LOW && lastBtnState == HIGH && (now - lastBtnMs) > 250) {
    lastBtnMs  = now;
    mode       = (AppMode)((mode + 1) % MODE_COUNT);
    needRedraw = true;
  }
  lastBtnState = btnNow;

  // ── Periodic sensor read + display update ──
  if (now - lastUpdateMs >= UPDATE_MS) {
    lastUpdateMs = now;

    // INA219 readings
    if (ina1_ok) {
      v1  = ina1.getBusVoltage_V();
      i1  = ina1.getCurrent_mA();
      p1  = ina1.getPower_mW();
      sh1 = ina1.getShuntVoltage_mV();
    }
    if (ina2_ok) {
      v2  = ina2.getBusVoltage_V();
      i2  = ina2.getCurrent_mA();
      p2  = ina2.getPower_mW();
      sh2 = ina2.getShuntVoltage_mV();
    }

    // Optocoupler states — LOW = sensor active (PC817 conducts)
    pnp_on = (digitalRead(PIN_OPTO_PNP) == LOW);
    npn_on = (digitalRead(PIN_OPTO_NPN) == LOW);

    // Render active screen
    switch (mode) {
      case MODE_MAIN:   drawMainScreen();         break;
      case MODE_CH1:    drawChannelScreen(false); break;
      case MODE_CH2:    drawChannelScreen(true);  break;
      case MODE_SIGNAL: drawSignalScreen();       break;
      default: break;
    }
  }
}
