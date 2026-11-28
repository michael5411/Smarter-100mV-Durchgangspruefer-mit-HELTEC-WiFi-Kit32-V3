/*
  DGP100mV_1_1  –  100 mV Durchgangsprüfer
  Hardware : Heltec WiFi Kit 32 V3 (ESP32-S3, OLED 128x64), Schaltplan Rev 3.0
  Basis    : Continuity_Tester_2_2_piezo_neu (WiFi Kit 8 / ESP8266)

  Neu gegenüber 2.2
  - Portierung auf ESP32-S3 (ADC in mV statt Rohwerten, Tabelle in mV)
  - OLED 128x64 mit Statuszeile (Sound, Akku)
  - Akkuanzeige über den Board-internen Teiler (GPIO1 / ADC_Ctrl GPIO37)
  - Ausschalten per Deep Sleep: Menü "Power Off" oder beide Tasten 2 s halten
  - Einschalten: ENTER (Ext0-Wakeup)
  - Auto-Off nach AUTO_OFF_MIN Minuten ohne Aktivität
  - Akku leer -> automatisches Ausschalten
  - Sound-Pulsmuster nicht mehr blockierend, Display wird laufend aktualisiert

  Pinbelegung (laut Schaltplan)
    GPIO2   Ausgang Operationsverstärker (ADC1_CH1)
    GPIO4   SELECT (nach GND)
    GPIO5   ENTER  (nach GND), Wake-up-Pin
    GPIO6   BUZZ   -> R7 -> BC817 -> Piezo
    GPIO38  PSW    -> Gate Q2 (LOW = Analogteil ein, R9 zieht auf HIGH = aus)
    GPIO17/18/21   OLED SDA / SCL / RST (Board intern)
    GPIO36  Vext   (LOW = OLED-Versorgung ein, Board intern)
    GPIO1   VBAT-Messung, GPIO37 ADC_Ctrl (Board intern)
    GPIO7   optional: USB-Erkennung (5V -> 100k/100k -> GPIO7), siehe PIN_USB_SENSE

  Bedienung
    Messmodus : SELECT kurz        -> Akkuanzeige % <-> Volt
                ENTER 5 s halten   -> Hauptmenü
                beide Tasten 2 s   -> Ausschalten
*/

#include <U8g2lib.h>
#include <Wire.h>
#include <EEPROM.h>
#include "driver/gpio.h"
#include "driver/rtc_io.h"
#include "esp_sleep.h"

#define FW_VERSION "1.1"

// ─── Hardware ────────────────────────────────────────────────────────────────
#define PIN_ADC        2      // Ausgang Operationsverstärker
#define PIN_SELECT     4
#define PIN_ENTER      5
#define PIN_BUZZER     6
#define PIN_PSW       38      // LOW = Analogteil ein
#define PIN_VEXT      36      // LOW = OLED an
#define PIN_OLED_RST  21
#define PIN_SDA       17
#define PIN_SCL       18
#define PIN_VBAT       1
#define PIN_ADC_CTRL  37
#define PIN_USB_SENSE -1      // -1 = nicht vorhanden; sonst z.B. 7 (5V über 100k/100k)

U8G2_SSD1306_128X64_NONAME_F_HW_I2C u8g2(U8G2_R0, PIN_OLED_RST, PIN_SCL, PIN_SDA);

// ─── Akku ────────────────────────────────────────────────────────────────────
#define VBAT_DIV            4.9f    // (390k + 100k) / 100k, Heltec-Teiler
#define VBAT_CAL            1.00f   // Feinabgleich: Multimeter / Anzeige
#define VBAT_CTRL_FORCE     -1      // -1 = Polarität von ADC_Ctrl automatisch erkennen, sonst HIGH/LOW
#define VBAT_CTRL_DEFAULT   HIGH    // Fallback (V3.2: HIGH, V3 / V3.1: LOW)
#define VBAT_SHUTDOWN_V     3.30f   // darunter automatisch ausschalten (0 = aus)
#define BAT_INTERVAL_MS     5000UL
#define BAT_FORCE_MS        30000UL // spätestens nach dieser Zeit messen, auch während Sound

const float SOC_V[]   = { 3.27, 3.61, 3.69, 3.71, 3.73, 3.75, 3.77, 3.79, 3.80, 3.82, 3.84,
                          3.85, 3.87, 3.91, 3.95, 3.98, 4.02, 4.08, 4.11, 4.15, 4.20 };
const int   SOC_PCT[] = {    0,    5,   10,   15,   20,   25,   30,   35,   40,   45,   50,
                            55,   60,   65,   70,   75,   80,   85,   90,   95,  100 };
const int   SOC_N     = 21;

int   vbatActive  = VBAT_CTRL_DEFAULT;
float vbatV       = 0.0;
int   vbatPct     = 0;
bool  usbOn       = false;
bool  showVolt    = false;
unsigned long lastBat = 0;
int   lowCount    = 0;

// ─── Auto-Off / Ausschalten ──────────────────────────────────────────────────
#define AUTO_OFF_MIN       10      // 0 = Auto-Off deaktiviert
#define POWEROFF_HOLD_MS   2000UL
#define ACTIVITY_DELTA_MV  25.0f   // Änderung des Messwerts, die als Aktivität zählt

unsigned long lastActivity = 0;
float         lastActMv    = 0;

// ─── EEPROM ──────────────────────────────────────────────────────────────────
#define EEPROM_SIZE     80
#define EEPROM_MAGIC    0xB2
#define ADDR_MAGIC      0
#define ADDR_SOUND      1
#define ADDR_LIMIT1     2
#define ADDR_LIMIT2     6
#define ADDR_LIMIT3     10
#define ADDR_CAL_FLAG   14
#define ADDR_RAWERROR   15      // float, 4 Bytes
#define ADDR_CAL_START  19      // 15 floats x 4 Bytes = 60 Bytes

// ─── Lookup-Tabelle (Default, theoretisch für Verstärkung 30) ────────────────
// Werte in mV am ADC-Pin (Ausgang des Operationsverstärkers)
const int LUT_SIZE = 15;
float lut_mv[LUT_SIZE] = {   0,  90, 147, 280, 402, 513,  709, 1021, 1258, 1523, 1822, 2020, 2267, 2513, 2735 };
float lut_rx[LUT_SIZE] = { 0.0, 0.3, 0.5, 1.0, 1.5, 2.0,  3.0,  5.0,  7.0, 10.0, 15.0, 20.0, 30.0, 50.0, 100.0 };

const float LUT_MV_DEFAULT[LUT_SIZE] = { 0, 90, 147, 280, 402, 513, 709, 1021, 1258, 1523, 1822, 2020, 2267, 2513, 2735 };
const float RAWERROR_DEFAULT = 0.0;

const int   QUICK_IDX[] = { 0, 3, 9, 12, 14 };
const float QUICK_RX[]  = { 0.0, 1.0, 10.0, 30.0, 100.0 };
const int   QUICK_SIZE  = 5;

// ─── Globale Variablen ───────────────────────────────────────────────────────
bool  soundOn   = true;
float limit1    = 1.0;
float limit2    = 10.0;
float limit3    = 50.0;
float rawerror  = RAWERROR_DEFAULT;   // Offset in mV (Kurzschluss)
float calOffset = 0.0;                // Offset während Kalibrierung
float cal_buffer[LUT_SIZE];

char          lastSig[40] = "";
unsigned long lastDraw    = 0;
unsigned long lastSerial  = 0;

// ─── Töne (passiver Piezo PS1240P02BT) ───────────────────────────────────────
// Limit 1 (<= limit1): Dauerton
// Limit 2 (<= limit2): 100 ms an / 100 ms aus
// Limit 3 (<= limit3): 100 ms an / 300 ms aus
// > Limit 3          : 100 ms an / 700 ms aus
#define BUZZER_FREQ  4000

bool buzzing = false;

void buzzOn()  { if (!buzzing) { tone(PIN_BUZZER, BUZZER_FREQ); buzzing = true; } }
void buzzOff() { if (buzzing)  { noTone(PIN_BUZZER); buzzing = false; } }

void beep(int dauer_ms) {
  buzzOff();
  tone(PIN_BUZZER, BUZZER_FREQ);
  delay(dauer_ms);
  noTone(PIN_BUZZER);
}

void beepUI()  { beep(100); }
void beepUI2() { beep(100); delay(100); beep(100); }

void soundUpdate(float r, bool overflow) {
  static int lastLevel = -1;
  static unsigned long t0 = 0;

  if (!soundOn || overflow) {
    buzzOff();
    lastLevel = -1;
    return;
  }
  int level = (r <= limit1) ? 0 : (r <= limit2) ? 1 : (r <= limit3) ? 2 : 3;
  if (level != lastLevel) { lastLevel = level; t0 = millis(); }

  if (level == 0) { buzzOn(); return; }

  unsigned long periode = 100UL + (level == 1 ? 100UL : level == 2 ? 300UL : 700UL);
  unsigned long phase   = (millis() - t0) % periode;
  if (phase < 100UL) buzzOn(); else buzzOff();
}

// ─── ADC ─────────────────────────────────────────────────────────────────────
uint32_t adcAvgMv(int pin, int n) {
  uint32_t sum = 0;
  for (int i = 0; i < n; i++) sum += analogReadMilliVolts(pin);
  return sum / n;
}

// Messwert am Ausgang des Operationsverstärkers, offsetkorrigiert (mV)
float readOutMv() {
  float mv = (float)adcAvgMv(PIN_ADC, 16) - rawerror;
  if (mv < 0) mv = 0;
  return mv;
}

// ─── Analogteil (Q2 / PSW) ───────────────────────────────────────────────────
void analogOn()  { pinMode(PIN_PSW, OUTPUT); digitalWrite(PIN_PSW, LOW);  delay(10); }
void analogOff() { pinMode(PIN_PSW, OUTPUT); digitalWrite(PIN_PSW, HIGH); }

// ─── Akku ────────────────────────────────────────────────────────────────────
int batPercent(float v) {
  if (v <= SOC_V[0])         return 0;
  if (v >= SOC_V[SOC_N - 1]) return 100;
  for (int i = 1; i < SOC_N; i++) {
    if (v <= SOC_V[i]) {
      float t = (v - SOC_V[i - 1]) / (SOC_V[i] - SOC_V[i - 1]);
      return (int)(SOC_PCT[i - 1] + t * (SOC_PCT[i] - SOC_PCT[i - 1]) + 0.5f);
    }
  }
  return 100;
}

// ADC_Ctrl-Polarität erkennen: bei aktivem Teiler ist der Messwert deutlich höher
void vbatDetect() {
#if VBAT_CTRL_FORCE >= 0
  vbatActive = VBAT_CTRL_FORCE;
#else
  pinMode(PIN_ADC_CTRL, OUTPUT);
  digitalWrite(PIN_ADC_CTRL, LOW);
  delay(30);
  uint32_t lo = adcAvgMv(PIN_VBAT, 16);
  digitalWrite(PIN_ADC_CTRL, HIGH);
  delay(30);
  uint32_t hi = adcAvgMv(PIN_VBAT, 16);
  pinMode(PIN_ADC_CTRL, INPUT);
  if      (hi > lo + 100) vbatActive = HIGH;
  else if (lo > hi + 100) vbatActive = LOW;
  else                    vbatActive = VBAT_CTRL_DEFAULT;
  Serial.printf("VBAT-Detect: LOW=%u mV, HIGH=%u mV -> aktiv=%s\n",
                (unsigned)lo, (unsigned)hi, vbatActive == HIGH ? "HIGH" : "LOW");
#endif
}

bool usbPresent() {
#if PIN_USB_SENSE >= 0
  return adcAvgMv(PIN_USB_SENSE, 8) > 1000;   // 5V über 100k/100k = 2,5 V
#else
  return false;
#endif
}

void batteryMeasure(bool first) {
  pinMode(PIN_ADC_CTRL, OUTPUT);
  digitalWrite(PIN_ADC_CTRL, vbatActive);
  delay(30);
  uint32_t mv = adcAvgMv(PIN_VBAT, 16);
  pinMode(PIN_ADC_CTRL, INPUT);                 // Teiler wieder aus

  float v = (mv / 1000.0f) * VBAT_DIV * VBAT_CAL;
  vbatV   = first ? v : (0.7f * vbatV + 0.3f * v);
  vbatPct = batPercent(vbatV);
  usbOn   = usbPresent();
  lastBat = millis();
}

void batteryString(char* buf, size_t n) {
  if (usbOn)         snprintf(buf, n, "USB");
  else if (showVolt) snprintf(buf, n, "%.2fV", vbatV);
  else               snprintf(buf, n, "%d%%", vbatPct);
}

// ─── Tiefschlaf ──────────────────────────────────────────────────────────────
void powerOff(const char* grund);

void releaseHolds() {
  gpio_deep_sleep_hold_dis();
  gpio_hold_dis((gpio_num_t)PIN_PSW);
  gpio_hold_dis((gpio_num_t)PIN_VEXT);
  gpio_hold_dis((gpio_num_t)PIN_BUZZER);
  rtc_gpio_deinit((gpio_num_t)PIN_ENTER);
}

// ─── EEPROM ──────────────────────────────────────────────────────────────────
bool lutValid(const float* a) {
  for (int i = 0; i < LUT_SIZE; i++) {
    if (isnan(a[i]) || a[i] < 0 || a[i] > 4000) return false;
    if (i > 0 && a[i] <= a[i - 1]) return false;
  }
  return true;
}

void eepromLoad() {
  EEPROM.begin(EEPROM_SIZE);
  if (EEPROM.read(ADDR_MAGIC) != EEPROM_MAGIC) return;
  soundOn = EEPROM.read(ADDR_SOUND);
  float l1, l2, l3, re;
  EEPROM.get(ADDR_LIMIT1, l1);
  EEPROM.get(ADDR_LIMIT2, l2);
  EEPROM.get(ADDR_LIMIT3, l3);
  EEPROM.get(ADDR_RAWERROR, re);
  if (!isnan(l1) && l1 >= 0) limit1 = l1;
  if (!isnan(l2) && l2 >= 0) limit2 = l2;
  if (!isnan(l3) && l3 >= 0) limit3 = l3;
  if (EEPROM.read(ADDR_CAL_FLAG) == 1) {
    float tmp[LUT_SIZE];
    for (int i = 0; i < LUT_SIZE; i++) EEPROM.get(ADDR_CAL_START + i * 4, tmp[i]);
    if (lutValid(tmp) && !isnan(re) && re >= 0 && re < 1000) {
      for (int i = 0; i < LUT_SIZE; i++) lut_mv[i] = tmp[i];
      rawerror = re;
    }
  }
}

void eepromSave() {
  EEPROM.write(ADDR_MAGIC, EEPROM_MAGIC);
  EEPROM.write(ADDR_SOUND, soundOn ? 1 : 0);
  EEPROM.put(ADDR_LIMIT1, limit1);
  EEPROM.put(ADDR_LIMIT2, limit2);
  EEPROM.put(ADDR_LIMIT3, limit3);
  EEPROM.commit();
}

// Nur aufrufen, wenn die Kalibrierung vollständig abgeschlossen ist
void eepromSaveCal() {
  for (int i = 0; i < LUT_SIZE; i++) lut_mv[i] = cal_buffer[i];
  rawerror = calOffset;
  EEPROM.write(ADDR_MAGIC, EEPROM_MAGIC);
  EEPROM.write(ADDR_CAL_FLAG, 1);
  EEPROM.put(ADDR_RAWERROR, rawerror);
  for (int i = 0; i < LUT_SIZE; i++) EEPROM.put(ADDR_CAL_START + i * 4, lut_mv[i]);
  EEPROM.commit();
}

void eepromReset() {
  soundOn  = true;
  limit1   = 1.0;
  limit2   = 10.0;
  limit3   = 50.0;
  rawerror = RAWERROR_DEFAULT;
  for (int i = 0; i < LUT_SIZE; i++) lut_mv[i] = LUT_MV_DEFAULT[i];
  EEPROM.write(ADDR_MAGIC, EEPROM_MAGIC);
  EEPROM.write(ADDR_SOUND, 1);
  EEPROM.write(ADDR_CAL_FLAG, 0);
  EEPROM.put(ADDR_LIMIT1, limit1);
  EEPROM.put(ADDR_LIMIT2, limit2);
  EEPROM.put(ADDR_LIMIT3, limit3);
  EEPROM.put(ADDR_RAWERROR, rawerror);
  EEPROM.commit();
}

// ─── Display ─────────────────────────────────────────────────────────────────
void dispText(const char* z1, const char* z2 = nullptr, const char* z3 = nullptr) {
  u8g2.clearBuffer();
  u8g2.setFont(u8g2_font_ncenB08_tr);
  if (z1) u8g2.drawStr(0, 16, z1);
  if (z2) u8g2.drawStr(0, 36, z2);
  if (z3) u8g2.drawStr(0, 56, z3);
  u8g2.sendBuffer();
}

void dispMenu(const char** items, int anzahl, int sel) {
  char z[3][28] = { "", "", "" };
  int zeilen = anzahl < 3 ? anzahl : 3;
  for (int k = 0; k < zeilen; k++) {
    int idx = (sel + k) % anzahl;
    snprintf(z[k], sizeof(z[k]), "%c %s", k == 0 ? '>' : ' ', items[idx]);
  }
  dispText(z[0], zeilen > 1 ? z[1] : nullptr, zeilen > 2 ? z[2] : nullptr);
}

void drawBatteryIcon(int x, int y, int pct, bool zeigeFuellung) {
  u8g2.drawFrame(x, y, 18, 9);
  u8g2.drawBox(x + 18, y + 2, 2, 5);
  if (zeigeFuellung) {
    int w = (14 * pct) / 100;
    if (w > 0) u8g2.drawBox(x + 2, y + 2, w, 5);
  }
}

void drawMessung(const char* valStr, bool overflow, const char* batStr, bool blinkSicht) {
  u8g2.clearBuffer();

  // Statuszeile
  u8g2.setFont(u8g2_font_6x10_tr);
  u8g2.drawStr(0, 9, soundOn ? "Sound ON" : "Sound OFF");
  int iconX = 128 - 22;
  int w = u8g2.getStrWidth(batStr);
  u8g2.drawStr(iconX - 4 - w, 9, batStr);
  if (blinkSicht) drawBatteryIcon(iconX, 1, vbatPct, !usbOn);

  // Messwert
  if (overflow) {
    u8g2.setFont(u8g2_font_logisoso20_tf);
    int b = u8g2.getUTF8Width(valStr);
    u8g2.drawUTF8((128 - b) / 2, 50, valStr);
  } else {
    u8g2.setFont(u8g2_font_logisoso28_tf);
    int w1 = u8g2.getUTF8Width(valStr);
    u8g2.setFont(u8g2_font_ncenB14_tr);
    int w2 = u8g2.getUTF8Width("Ohm");
    int x  = (128 - (w1 + 6 + w2)) / 2;
    if (x < 0) x = 0;
    u8g2.setFont(u8g2_font_logisoso28_tf);
    u8g2.drawUTF8(x, 54, valStr);
    u8g2.setFont(u8g2_font_ncenB14_tr);
    u8g2.drawUTF8(x + w1 + 6, 54, "Ohm");
  }
  u8g2.sendBuffer();
}

// ─── Tasten ──────────────────────────────────────────────────────────────────
bool selectPressed() { return digitalRead(PIN_SELECT) == LOW; }
bool enterPressed()  { return digitalRead(PIN_ENTER)  == LOW; }

void waitRelease() {
  while (selectPressed() || enterPressed()) delay(10);
  delay(50);
}

bool abbruchGedrueckt() {
  if (selectPressed() && enterPressed()) {
    int t = 0;
    while (selectPressed() && enterPressed()) {
      delay(100); t += 100;
      if (t >= 1000) {
        beepUI();
        dispText("Abbruch", "");
        delay(1000);
        waitRelease();
        return true;
      }
    }
  }
  return false;
}

int enterHaltezeit(int schwelle_ms = 0, const char* anzeigeText = nullptr) {
  int t = 0;
  bool signalGegeben = false;
  while (enterPressed()) {
    delay(100); t += 100;
    if (!signalGegeben && schwelle_ms > 0 && t >= schwelle_ms) {
      beepUI();
      if (anzeigeText) dispText(anzeigeText, "");
      signalGegeben = true;
    }
  }
  return t;
}

// ─── Lookup ──────────────────────────────────────────────────────────────────
float lookup_rx(float mv) {
  if (mv <= lut_mv[0])            return 0.0;
  if (mv >= lut_mv[LUT_SIZE - 1]) return 9999.0;
  for (int i = 1; i < LUT_SIZE; i++) {
    if (mv <= lut_mv[i]) {
      float divisor = lut_mv[i] - lut_mv[i - 1];
      if (divisor == 0) return lut_rx[i - 1];
      float t = (mv - lut_mv[i - 1]) / divisor;
      return lut_rx[i - 1] + t * (lut_rx[i] - lut_rx[i - 1]);
    }
  }
  return 9999.0;
}

// ─── Kalibrierung ────────────────────────────────────────────────────────────
bool calEinzelMessung(int idx, float r_soll) {
  char z1[28];
  if (r_soll == 0.0) snprintf(z1, sizeof(z1), "Kurzschluss anlegen");
  else               snprintf(z1, sizeof(z1), "%.1f Ohm anlegen", r_soll);
  dispText(z1, "ENTER druecken");

  while (true) {
    if (abbruchGedrueckt()) return false;
    if (enterPressed()) {
      waitRelease();
      float mv = (float)adcAvgMv(PIN_ADC, 32) - calOffset;
      if (mv < 0) mv = 0;
      cal_buffer[idx] = mv;
      char z2[28];
      snprintf(z2, sizeof(z2), "%d mV OK", (int)(mv + 0.5f));
      dispText(z1, z2);
      beepUI();
      delay(1000);
      return true;
    }
    delay(20);
  }
}

void interpoliereQuick() {
  for (int seg = 0; seg < QUICK_SIZE - 1; seg++) {
    int i0 = QUICK_IDX[seg];
    int i1 = QUICK_IDX[seg + 1];
    float v0 = cal_buffer[i0];
    float v1 = cal_buffer[i1];
    for (int i = i0 + 1; i < i1; i++) {
      float t = (lut_rx[i] - lut_rx[i0]) / (lut_rx[i1] - lut_rx[i0]);
      cal_buffer[i] = v0 + t * (v1 - v0);
    }
  }
}

bool calOffsetMessen() {
  dispText("Klemmen kurzschl.", "dann ENTER");
  while (true) {
    if (abbruchGedrueckt()) return false;
    if (enterPressed()) {
      calOffset = (float)adcAvgMv(PIN_ADC, 32);
      waitRelease();
      beepUI();
      return true;
    }
    delay(20);
  }
}

bool calAbschluss() {
  for (int i = 1; i < LUT_SIZE; i++) {
    if (cal_buffer[i] <= cal_buffer[i - 1]) {
      beepUI2();
      dispText("Fehler: Werte nicht", "aufsteigend!", "Nicht gespeichert");
      delay(3000);
      return false;
    }
  }
  eepromSaveCal();
  dispText("Kalibrierung OK", "Werte gespeichert");
  beepUI2();
  delay(2000);
  return true;
}

bool menuCalQuick() {
  dispText("Schnellkal. 5 Pkte", "ENTER zum Start");
  waitRelease();
  while (!enterPressed()) {
    if (abbruchGedrueckt()) return false;
    delay(20);
  }
  waitRelease();

  for (int i = 0; i < LUT_SIZE; i++) cal_buffer[i] = lut_mv[i];
  if (!calOffsetMessen()) return false;
  for (int i = 0; i < QUICK_SIZE; i++) {
    if (!calEinzelMessung(QUICK_IDX[i], QUICK_RX[i])) return false;
  }
  interpoliereQuick();
  return calAbschluss();
}

bool menuCalFull() {
  dispText("Vollkal. 15 Pkte", "ENTER zum Start");
  waitRelease();
  while (!enterPressed()) {
    if (abbruchGedrueckt()) return false;
    delay(20);
  }
  waitRelease();

  for (int i = 0; i < LUT_SIZE; i++) cal_buffer[i] = lut_mv[i];
  if (!calOffsetMessen()) return false;
  for (int i = 0; i < LUT_SIZE; i++) {
    if (!calEinzelMessung(i, lut_rx[i])) return false;
  }
  return calAbschluss();
}

void menuCalibration() {
  const char* items[] = { "Quick (5 Punkte)", "Full  (15 Punkte)" };
  const int anzahl = 2;
  int sel = 0;

  while (true) {
    dispMenu(items, anzahl, sel);
    if (selectPressed()) { sel = (sel + 1) % anzahl; waitRelease(); delay(150); }
    if (enterPressed()) {
      waitRelease();
      dispText("ENTER 3s halten", "zum Starten");
      while (!enterPressed()) delay(20);
      int t = enterHaltezeit(3000, "Calibration...");
      if (t >= 3000) {
        waitRelease();
        if (sel == 0) menuCalQuick();
        else          menuCalFull();
        return;
      } else {
        waitRelease();
        dispText("Abgebrochen", "");
        delay(1000);
      }
    }
    delay(50);
  }
}

// ─── Reset Default ───────────────────────────────────────────────────────────
void menuReset() {
  dispText("ENTER 3s halten", "fuer Reset");
  while (!enterPressed()) delay(20);
  int t = enterHaltezeit(3000, "Reset...");
  if (t >= 3000) {
    waitRelease();
    eepromReset();
    dispText("Reset OK", "Default-Werte aktiv");
    beepUI2();
    delay(2000);
  } else {
    waitRelease();
    dispText("Abgebrochen", "");
    delay(1000);
  }
}

// ─── Limits ──────────────────────────────────────────────────────────────────
void setEinLimit(int nr, float* limit) {
  char z1[28];
  snprintf(z1, sizeof(z1), "Limit %d anlegen", nr);
  dispText(z1, "dann ENTER");
  waitRelease();
  while (!enterPressed()) delay(20);
  float r = lookup_rx(readOutMv());
  *limit = r;
  char z2[28];
  snprintf(z2, sizeof(z2), "= %.1f Ohm", r);
  dispText(z1, z2);
  beepUI();
  waitRelease();
  delay(1500);
}

void menuLimits() {
  const char* items[] = { "Limit 1", "Limit 2", "Limit 3" };
  const int anzahl = 3;
  int sel = 0;
  while (true) {
    dispMenu(items, anzahl, sel);
    if (selectPressed()) { sel = (sel + 1) % anzahl; waitRelease(); delay(150); }
    if (enterPressed()) {
      waitRelease();
      if      (sel == 0) setEinLimit(1, &limit1);
      else if (sel == 1) setEinLimit(2, &limit2);
      else               setEinLimit(3, &limit3);
      eepromSave();
      return;
    }
    delay(50);
  }
}

// ─── Sound ───────────────────────────────────────────────────────────────────
void menuSound() {
  const char* items[] = { "ON", "OFF" };
  const int anzahl = 2;
  int sel = soundOn ? 0 : 1;
  while (true) {
    dispMenu(items, anzahl, sel);
    if (selectPressed()) { sel = (sel + 1) % anzahl; waitRelease(); }
    if (enterPressed()) {
      soundOn = (sel == 0);
      eepromSave();
      beepUI();
      waitRelease();
      return;
    }
    delay(50);
  }
}

// ─── Hauptmenü ───────────────────────────────────────────────────────────────
void hauptmenu() {
  const char* items[] = { "Sound ON/OFF", "Set Limits", "Calibration", "Reset Default", "Power Off", "Zurueck" };
  const int anzahl = 6;
  int sel = 0;
  while (true) {
    dispMenu(items, anzahl, sel);
    if (selectPressed()) { sel = (sel + 1) % anzahl; waitRelease(); delay(150); }
    if (enterPressed()) {
      waitRelease();
      if      (sel == 0) menuSound();
      else if (sel == 1) menuLimits();
      else if (sel == 2) menuCalibration();
      else if (sel == 3) menuReset();
      else if (sel == 4) powerOff("Ausschalten");
      return;
    }
    delay(50);
  }
}

// ─── Ausschalten (Deep Sleep) ────────────────────────────────────────────────
void powerOff(const char* grund) {
  buzzOff();
  dispText(grund, "ENTER = Einschalten");
  beepUI2();
  delay(1500);
  waitRelease();                       // sonst weckt eine noch gedrückte ENTER-Taste sofort wieder auf

  Serial.println("Deep Sleep");
  Serial.flush();

  u8g2.setPowerSave(1);
  analogOff();                         // Q2 sperrt (R9 hält das Gate zusätzlich auf HIGH)
  pinMode(PIN_ADC_CTRL, INPUT);
  pinMode(PIN_VEXT, OUTPUT);
  digitalWrite(PIN_VEXT, HIGH);        // OLED-Versorgung aus
  pinMode(PIN_BUZZER, OUTPUT);
  digitalWrite(PIN_BUZZER, LOW);

  gpio_hold_en((gpio_num_t)PIN_PSW);
  gpio_hold_en((gpio_num_t)PIN_VEXT);
  gpio_hold_en((gpio_num_t)PIN_BUZZER);
  gpio_deep_sleep_hold_en();

  esp_sleep_enable_ext0_wakeup((gpio_num_t)PIN_ENTER, 0);   
  rtc_gpio_pullup_en((gpio_num_t)PIN_ENTER);
  rtc_gpio_pulldown_dis((gpio_num_t)PIN_ENTER);

  esp_deep_sleep_start();
}

// ─── Tastenbehandlung im Messmodus ───────────────────────────────────────────
void handleKeys() {
  if (!selectPressed() && !enterPressed()) return;
  delay(60);                           // Zeit für gleichzeitiges Drücken / Entprellen
  bool s = selectPressed();
  bool e = enterPressed();
  if (!s && !e) return;

  lastActivity = millis();
  buzzOff();

  if (s && e) {
    dispText("Beide Tasten halten", "2 s = Ausschalten");
    unsigned long t0 = millis();
    while (selectPressed() && enterPressed()) {
      if (millis() - t0 >= POWEROFF_HOLD_MS) powerOff("Ausschalten");
      delay(20);
    }
    waitRelease();
  } else if (e) {
    int t = enterHaltezeit(5000, "Menue");
    if (t >= 5000) {
      waitRelease();
      hauptmenu();
    }
  } else {
    showVolt = !showVolt;
    waitRelease();
  }
  lastSig[0]   = 0;
  lastActivity = millis();
}

// ─── Setup ───────────────────────────────────────────────────────────────────
void setup() {
  setCpuFrequencyMhz(80);              // spart Strom, reicht für alles hier
  releaseHolds();                      // Pad-Hold aus dem Deep Sleep lösen

  pinMode(PIN_PSW, OUTPUT);
  digitalWrite(PIN_PSW, HIGH);         // Analogteil zunächst aus
  pinMode(PIN_BUZZER, OUTPUT);
  digitalWrite(PIN_BUZZER, LOW);
  pinMode(PIN_SELECT, INPUT_PULLUP);
  pinMode(PIN_ENTER,  INPUT_PULLUP);

  Serial.begin(115200);

  pinMode(PIN_VEXT, OUTPUT);
  digitalWrite(PIN_VEXT, LOW);         // OLED-Versorgung ein
  delay(50);
  u8g2.begin();
  u8g2.setBusClock(400000);

  analogReadResolution(12);
  analogSetPinAttenuation(PIN_ADC,  ADC_11db);   // 0 ... ca. 3,1 V
  analogSetPinAttenuation(PIN_VBAT, ADC_2_5db);  // 0 ... ca. 1,25 V (VBAT / 4,9)
#if PIN_USB_SENSE >= 0
  analogSetPinAttenuation(PIN_USB_SENSE, ADC_11db);
#endif

  eepromLoad();
  for (int i = 0; i < LUT_SIZE; i++) cal_buffer[i] = lut_mv[i];

  vbatDetect();
  batteryMeasure(true);

  Serial.println("DGP100mV " FW_VERSION);
  Serial.printf("rawerror: %.1f mV\n", rawerror);
  for (int i = 0; i < LUT_SIZE; i++) Serial.printf("lut_mv[%d] = %.1f\n", i, lut_mv[i]);
  Serial.printf("VBAT: %.2f V (%d%%)\n", vbatV, vbatPct);

  if (VBAT_SHUTDOWN_V > 0 && !usbOn && vbatV < VBAT_SHUTDOWN_V) {
    powerOff("Akku leer");
  }

  char z3[28];
  if (usbOn) snprintf(z3, sizeof(z3), "USB  Akku %.2fV", vbatV);
  else       snprintf(z3, sizeof(z3), "Akku %d%%  %.2fV", vbatPct, vbatV);
  dispText("Continuity Tester", "art-of-electronics", z3);
  delay(esp_sleep_get_wakeup_cause() == ESP_SLEEP_WAKEUP_EXT0 ? 800 : 1500);

  analogOn();
  lastActivity = millis();
  lastActMv    = readOutMv();
}

// ─── Hauptschleife ───────────────────────────────────────────────────────────
void loop() {
  handleKeys();

  float mv       = readOutMv();
  float r_x      = lookup_rx(mv);
  bool  overflow = (r_x >= 9999.0);

  // Aktivität erkennen (Messwert ändert sich) -> Auto-Off-Timer zurücksetzen
  if (fabsf(mv - lastActMv) > ACTIVITY_DELTA_MV) {
    lastActMv    = mv;
    lastActivity = millis();
  }

  soundUpdate(r_x, overflow);

  // Akku messen: bevorzugt, wenn gerade kein Ton läuft
  unsigned long now = millis();
  if ((now - lastBat >= BAT_INTERVAL_MS && !buzzing) || (now - lastBat >= BAT_FORCE_MS)) {
    buzzOff();
    batteryMeasure(false);
    if (VBAT_SHUTDOWN_V > 0 && !usbOn && vbatV < VBAT_SHUTDOWN_V) {
      if (++lowCount >= 3) powerOff("Akku leer");
    } else {
      lowCount = 0;
    }
  }

  // Display nur bei Änderung neu zeichnen
  char valStr[12];
  if (overflow)          snprintf(valStr, sizeof(valStr), "Overflow");
  else if (r_x < 10.0)   snprintf(valStr, sizeof(valStr), "%.1f", r_x);
  else                   snprintf(valStr, sizeof(valStr), "%.0f", r_x);

  char batStr[10];
  batteryString(batStr, sizeof(batStr));
  bool blinkSicht = usbOn || vbatPct > 10 || ((millis() / 500) % 2 == 0);

  char sig[40];
  snprintf(sig, sizeof(sig), "%s|%s|%d|%d", valStr, batStr, soundOn ? 1 : 0, blinkSicht ? 1 : 0);
  if (strcmp(sig, lastSig) != 0 && millis() - lastDraw >= 120) {
    drawMessung(valStr, overflow, batStr, blinkSicht);
    strcpy(lastSig, sig);
    lastDraw = millis();
  }

  if (millis() - lastSerial >= 500) {
    lastSerial = millis();
    Serial.printf("mV: %.0f  Rx: %.1f  Vbat: %.2f V (%d%%)%s\n",
                  mv, r_x, vbatV, vbatPct, usbOn ? " USB" : "");
  }

  if (AUTO_OFF_MIN > 0 && millis() - lastActivity > (unsigned long)AUTO_OFF_MIN * 60000UL) {
    powerOff("Auto-Off");
  }

  delay(10);
}
