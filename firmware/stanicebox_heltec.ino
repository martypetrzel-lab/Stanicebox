/*
  Heltec Směnový informační panel v0.8.2
  Deska: Heltec WiFi LoRa 32 V4 / V4-R8 (ESP32-S3)
  Autor: připraveno pro Martina

  Funkce:
  - Wi-Fi priorita: Hasiči -> Internet98 -> nouzový AP
  - Mobilní webová administrace
  - 24h směny C -> A -> B, střídání v 06:00
  - Reference: 1. 1. 2026 06:00 = směna C
  - LCD 20x4 přes I2C
  - 3 LED pro A/B/C
  - události ve 14:00 a 22:00 na LCD
  - statistiky směn pro aktuální rok
  - web OTA aktualizace firmware
  - automatické přepínání LCD obrazovek
  - aktuální počasí pro Mstětice z Open-Meteo
  - český svátek/jmeniny z SvatkyAPI.cz
  - rezervované I2S piny pro budoucí MAX98357A + reproduktor
  - stav baterie: napětí, procenta a zdroj USB / baterie na webu a poslední LCD stránce

  Potřebné knihovny:
  - LiquidCrystal_I2C (Frank de Brabander nebo kompatibilní)
  - ArduinoJson 6.x nebo 7.x
  - knihovny ESP32 jsou součástí Arduino ESP32 core

  DŮLEŽITÉ:
  - LCD I2C backpack bývá 5V. Pro SDA/SCL použij obousměrný převodník úrovní
    3,3 V <-> 5 V, nebo ověř, že tvůj konkrétní backpack bezpečně funguje na 3,3 V.
  - LED vždy přes 220-470 ohm.
*/

#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Update.h>
#include <Preferences.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <HTTPClient.h>
#include <WiFiClientSecure.h>
#include <ArduinoJson.h>
#include <time.h>

// ============================================================
//                       UŽIVATELSKÉ NASTAVENÍ
// ============================================================

static const char* WIFI1_SSID = "Hasiči";
static const char* WIFI1_PASS = "12345678";

static const char* WIFI2_SSID = "Internet98";
static const char* WIFI2_PASS = "Internet98";

// Nouzová Wi-Fi vytvořená panelem, když se nepřipojí k žádné známé síti.
static const char* AP_SSID = "SmenovyPanel";
static const char* AP_PASS = "Hasici2026";

// Časové pásmo ČR včetně automatického letního času.
static const char* TZ_CZECH = "CET-1CEST,M3.5.0/2,M10.5.0/3";
static const char* NTP1 = "pool.ntp.org";
static const char* NTP2 = "time.google.com";
static const char* NTP3 = "cz.pool.ntp.org";

// Railway cloud. Doplň veřejnou doménu služby a stejný klíč jako DEVICE_API_KEY
// v Railway. Koncové lomítko v CLOUD_BASE_URL není potřeba.
const char* CLOUD_BASE_URL = "https://DOPLNIT.up.railway.app";
const char* DEVICE_ID = "stanicebox-01";
const char* DEVICE_API_KEY = "DOPLNIT";
const char* FIRMWARE_VERSION = "0.8.3-cloud";

static const uint32_t CLOUD_MESSAGE_INTERVAL_MS = 5000UL;
static const uint32_t CLOUD_STATUS_INTERVAL_MS = 15000UL;
static const uint16_t CLOUD_HTTP_TIMEOUT_MS = 3500;

// LCD adresa: nejčastěji 0x27, někdy 0x3F.
static const uint8_t LCD_ADDRESS = 0x27;
static const uint8_t LCD_COLUMNS = 20;
static const uint8_t LCD_ROWS = 4;

// Poloha Mstětice, část obce Zeleneč.
static const float WEATHER_LATITUDE = 50.14219f;
static const float WEATHER_LONGITUDE = 14.69302f;
static const char* WEATHER_LOCATION = "Mstetice";

// Data se obnovují automaticky. Open-Meteo nevyžaduje API klíč.
static const uint32_t WEATHER_UPDATE_INTERVAL_MS = 15UL * 60UL * 1000UL;
static const uint32_t NAMEDAY_UPDATE_INTERVAL_MS = 6UL * 60UL * 60UL * 1000UL;

// ============================================================
//                          GPIO MAPA
// ============================================================
// Vybrané piny jsou mimo běžně používané piny LoRa, interní OLED a USB.
// Pokud máš jinou hardwarovou revizi, před pájením porovnej potisk/pin mapu.

// I2C pro externí LCD
static const uint8_t PIN_I2C_SDA = 47;
static const uint8_t PIN_I2C_SCL = 48;


// LED: GPIO -> rezistor 330 ohm -> anoda LED, katoda -> GND
static const uint8_t PIN_LED_A = 38;
static const uint8_t PIN_LED_B = 39;
static const uint8_t PIN_LED_C = 40;

// Tlačítka jsou zapojena mezi GPIO a GND.
// Používá se interní INPUT_PULLUP, externí odpor není potřeba.
static const uint8_t PIN_BUTTON_1 = 4;
static const uint8_t PIN_BUTTON_2 = 5;
static const uint8_t PIN_BUTTON_3 = 6;

// Aktivní bzučák: řídicí vstup / tranzistor na GPIO7.
// Aktivní bzučák pípá při logické HIGH, není potřeba PWM ani tone().
static const uint8_t PIN_BUZZER = 7;
static const bool BUZZER_ACTIVE_LEVEL = HIGH;

// Vestavěné měření baterie Heltec V4.
// GPIO37 zapne odporový dělič, GPIO1 změří napětí baterie.
static const uint8_t PIN_BATTERY_ADC = 1;
static const uint8_t PIN_BATTERY_ADC_CTRL = 37;
static const float BATTERY_DIVIDER_FACTOR = 4.90f;

// Rozpoznání USB vyžaduje jednoduchý odporový dělič:
// VUSB/5V --- 100 kΩ --- GPIO17 --- 100 kΩ --- GND
// Na GPIO nikdy nepřipojuj 5 V přímo.
static const uint8_t PIN_USB_SENSE = 17;
static const uint16_t USB_PRESENT_THRESHOLD_MV = 1000;

// Rezervováno do budoucna pro digitální I2S zesilovač MAX98357A.
// Zatím se v programu nepoužívá, takže není potřeba instalovat audio knihovny.
// MAX98357A potřebuje tři signály: BCLK, LRC/WS a DIN.
static const uint8_t PIN_I2S_BCLK_RESERVED = 41;
static const uint8_t PIN_I2S_LRC_RESERVED  = 42;
static const uint8_t PIN_I2S_DOUT_RESERVED = 45;

// ============================================================
//                         GLOBÁLNÍ OBJEKTY
// ============================================================

LiquidCrystal_I2C* lcd = nullptr;
uint8_t detectedLcdAddress = 0;
WebServer server(80);
Preferences preferences;

enum ShiftId : uint8_t { SHIFT_C = 0, SHIFT_A = 1, SHIFT_B = 2 };

struct ShiftState {
  ShiftId id = SHIFT_C;
  time_t start = 0;
  time_t end = 0;
  long cycleDay = 0;
};

struct WeatherState {
  bool valid = false;
  float temperature = 0.0f;
  float apparentTemperature = 0.0f;
  float humidity = 0.0f;
  float windSpeed = 0.0f;
  int weatherCode = -1;
  time_t updatedAt = 0;
  String description = "Nejsou data";
};

WeatherState weather;
String todayNameday = "Nejsou data";
bool namedayValid = false;
time_t namedayUpdatedAt = 0;

bool lcdReady = false;
bool backlightOn = true;
bool apMode = false;
bool timeValid = false;
bool alertActive = false;
bool autoPageRotation = true;
bool ledTestActive = false;

struct ButtonState {
  uint8_t pin;
  bool stableState;
  bool lastReading;
  bool longPressHandled;
  uint32_t lastDebounceMs;
  uint32_t pressedAtMs;
};

ButtonState button1 = {PIN_BUTTON_1, HIGH, HIGH, false, 0, 0};
ButtonState button2 = {PIN_BUTTON_2, HIGH, HIGH, false, 0, 0};
ButtonState button3 = {PIN_BUTTON_3, HIGH, HIGH, false, 0, 0};

static const uint32_t BUTTON_DEBOUNCE_MS = 40UL;
static const uint32_t BUTTON_LONG_PRESS_MS = 1200UL;
static const uint32_t LED_TEST_DURATION_MS = 3000UL;
uint32_t ledTestUntilMs = 0;

uint8_t currentPage = 0;
static const uint8_t PAGE_COUNT = 6;
static const uint32_t PAGE_SWITCH_INTERVAL_MS = 10000UL;

uint32_t lastLcdRefreshMs = 0;
uint32_t lastPageSwitchMs = 0;
uint32_t lastWifiCheckMs = 0;
uint32_t lastNtpRetryMs = 0;
uint32_t alertUntilMs = 0;
uint32_t lastSerialStatusMs = 0;
uint32_t lastWeatherUpdateMs = 0;
uint32_t lastNamedayUpdateMs = 0;
bool weatherFirstAttemptDone = false;
bool namedayFirstAttemptDone = false;

int lastAlertDayOfYear14 = -1;
int lastAlertDayOfYear22 = -1;

String deviceName = "Smenovy panel";
String lastEvent = "Start zařízení";

// Vlastní zpráva z webové administrace.
// Zpráva zůstává aktivní a uložená i po restartu, dokud ji uživatel nesmaže.
String customMessage = "";
bool customMessageActive = false;
static const size_t CUSTOM_MESSAGE_MAX_LENGTH = 240;

// Bzučák
bool buzzerEnabled = true;
int lastShiftForBuzzer = -1;

// Stav napájení
float batteryVoltage = 0.0f;
uint8_t batteryPercent = 0;
bool usbPowerPresent = false;
uint32_t lastPowerUpdateMs = 0;
static const uint32_t POWER_UPDATE_INTERVAL_MS = 5000UL;

// Railway běží v oddělené FreeRTOS úloze. Hlavní loop proto nikdy nečeká
// na DNS, TLS ani odpověď serveru.
TaskHandle_t cloudTaskHandle = nullptr;
SemaphoreHandle_t cloudMutex = nullptr;
String lastCloudMessageId = "";
String pendingCloudMessageId = "";
String pendingCloudMessageText = "";
String pendingCloudClearId = "";
String pendingCloudAckId = "";
String pendingCloudClearAckId = "";
bool pendingCloudMessage = false;
bool pendingCloudClear = false;

void cloudWorkerTask(void* parameter);
void processCloudResults();
bool cloudConfigured();

// ============================================================
//                      POMOCNÉ FUNKCE
// ============================================================

String htmlEscape(const String& input) {
  String out;
  out.reserve(input.length() + 16);
  for (size_t i = 0; i < input.length(); ++i) {
    const char c = input[i];
    switch (c) {
      case '&': out += F("&amp;"); break;
      case '<': out += F("&lt;"); break;
      case '>': out += F("&gt;"); break;
      case '"': out += F("&quot;"); break;
      case '\'': out += F("&#39;"); break;
      default: out += c; break;
    }
  }
  return out;
}

String lcdAscii(String text) {
  // Základní převod českých UTF-8 znaků na znaky bezpečné pro běžný LCD 20x4.
  const char* from[] = {
    "á","č","ď","é","ě","í","ň","ó","ř","š","ť","ú","ů","ý","ž",
    "Á","Č","Ď","É","Ě","Í","Ň","Ó","Ř","Š","Ť","Ú","Ů","Ý","Ž"
  };
  const char* to[] = {
    "a","c","d","e","e","i","n","o","r","s","t","u","u","y","z",
    "A","C","D","E","E","I","N","O","R","S","T","U","U","Y","Z"
  };

  for (size_t i = 0; i < sizeof(from) / sizeof(from[0]); ++i) {
    text.replace(from[i], to[i]);
  }

  text.replace("\r", " ");
  text.replace("\n", " ");
  text.replace("\t", " ");

  while (text.indexOf("  ") >= 0) {
    text.replace("  ", " ");
  }

  text.trim();
  return text;
}

void splitMessageToLcdLines(const String& input, String lines[3]) {
  String remaining = lcdAscii(input);
  for (uint8_t i = 0; i < 3; ++i) lines[i] = "";

  for (uint8_t row = 0; row < 3 && remaining.length() > 0; ++row) {
    if (remaining.length() <= LCD_COLUMNS) {
      lines[row] = remaining;
      remaining = "";
      break;
    }

    int cut = LCD_COLUMNS;
    for (int i = LCD_COLUMNS; i > 0; --i) {
      if (remaining.charAt(i) == ' ') {
        cut = i;
        break;
      }
    }

    lines[row] = remaining.substring(0, cut);
    remaining = remaining.substring(cut);
    remaining.trim();
  }

  // Když je zpráva delší než tři řádky, označíme poslední řádek třemi tečkami.
  if (remaining.length() > 0) {
    String& last = lines[2];
    if (last.length() > LCD_COLUMNS - 3) {
      last = last.substring(0, LCD_COLUMNS - 3);
    }
    last += "...";
  }
}

void showCustomMessageOnLcd() {
  if (!lcdReady || !customMessageActive || customMessage.length() == 0) return;

  String lines[3];
  splitMessageToLcdLines(customMessage, lines);

  lcdLine(0, "VZKAZ Z WEBU");
  lcdLine(1, lines[0]);
  lcdLine(2, lines[1]);
  lcdLine(3, lines[2]);
}

String jsonEscape(const String& input) {
  String out;
  out.reserve(input.length() + 16);

  for (size_t i = 0; i < input.length(); ++i) {
    const char c = input[i];

    switch (c) {
      case '\\':
        out += "\\\\";
        break;
      case '"':
        out += "\\\"";
        break;
      case '\n':
        out += "\\n";
        break;
      case '\r':
        out += "\\r";
        break;
      case '\t':
        out += "\\t";
        break;
      default:
        if (static_cast<uint8_t>(c) >= 0x20) {
          out += c;
        }
        break;
    }
  }

  return out;
}

String twoDigits(int value) {
  char buffer[4];
  snprintf(buffer, sizeof(buffer), "%02d", value);
  return String(buffer);
}

String shiftName(ShiftId id) {
  switch (id) {
    case SHIFT_A: return "A";
    case SHIFT_B: return "B";
    default: return "C";
  }
}

int positiveModulo(long value, int modulo) {
  int result = value % modulo;
  return result < 0 ? result + modulo : result;
}

time_t makeLocalTime(int year, int month, int day, int hour, int minute, int second) {
  struct tm t = {};
  t.tm_year = year - 1900;
  t.tm_mon = month - 1;
  t.tm_mday = day;
  t.tm_hour = hour;
  t.tm_min = minute;
  t.tm_sec = second;
  t.tm_isdst = -1;
  return mktime(&t);
}

bool isTimeValid() {
  time_t now = time(nullptr);
  return now > 1700000000; // bezpečně po roce 2023
}

ShiftState calculateShift(time_t now) {
  ShiftState state;
  const time_t reference = makeLocalTime(2026, 1, 1, 6, 0, 0);
  const long secondsPerShift = 24L * 60L * 60L;

  // Pro běžné použití je rozdíl kolem změny DST řešen přes lokální 06:00:
  // Určíme "služební den" podle lokálního data a hranice 06:00.
  struct tm localNow {};
  localtime_r(&now, &localNow);

  int serviceYear = localNow.tm_year + 1900;
  int serviceMonth = localNow.tm_mon + 1;
  int serviceDay = localNow.tm_mday;

  if (localNow.tm_hour < 6) {
    time_t midday = makeLocalTime(serviceYear, serviceMonth, serviceDay, 12, 0, 0);
    midday -= 24L * 60L * 60L;
    struct tm previous {};
    localtime_r(&midday, &previous);
    serviceYear = previous.tm_year + 1900;
    serviceMonth = previous.tm_mon + 1;
    serviceDay = previous.tm_mday;
  }

  const time_t serviceStart = makeLocalTime(serviceYear, serviceMonth, serviceDay, 6, 0, 0);

  // Počet kalendářních dnů přes poledne omezuje problém 23/25h dne při DST.
  const time_t refNoon = makeLocalTime(2026, 1, 1, 12, 0, 0);
  const time_t serviceNoon = makeLocalTime(serviceYear, serviceMonth, serviceDay, 12, 0, 0);
  const long cycleDay = lround(difftime(serviceNoon, refNoon) / secondsPerShift);

  const int index = positiveModulo(cycleDay, 3);
  state.id = static_cast<ShiftId>(index); // 0=C, 1=A, 2=B
  state.start = serviceStart;

  // Konec je následující kalendářní den v 06:00, ne prostě +86400 kvůli DST.
  time_t nextNoon = serviceNoon + 24L * 60L * 60L;
  struct tm nextDate {};
  localtime_r(&nextNoon, &nextDate);
  state.end = makeLocalTime(
    nextDate.tm_year + 1900,
    nextDate.tm_mon + 1,
    nextDate.tm_mday,
    6, 0, 0
  );

  state.cycleDay = cycleDay;
  return state;
}

String formatDateTime(time_t value) {
  if (!timeValid || value <= 0) return "--";
  struct tm t {};
  localtime_r(&value, &t);
  char buffer[32];
  strftime(buffer, sizeof(buffer), "%d.%m.%Y %H:%M", &t);
  return String(buffer);
}

String formatClock(time_t value) {
  if (!timeValid || value <= 0) return "--:--";
  struct tm t {};
  localtime_r(&value, &t);
  char buffer[8];
  strftime(buffer, sizeof(buffer), "%H:%M", &t);
  return String(buffer);
}

String formatDate(time_t value) {
  if (!timeValid || value <= 0) return "--.--.----";
  struct tm t {};
  localtime_r(&value, &t);
  char buffer[16];
  strftime(buffer, sizeof(buffer), "%d.%m.%Y", &t);
  return String(buffer);
}

String formatRemaining(time_t endTime, time_t now) {
  if (!timeValid || endTime <= now) return "0 min";
  long total = static_cast<long>(difftime(endTime, now));
  const long hours = total / 3600L;
  const long minutes = (total % 3600L) / 60L;

  if (hours > 0) {
    return String(hours) + " h " + String(minutes) + " min";
  }
  return String(minutes) + " min";
}

String uptimeString() {
  uint32_t totalSeconds = millis() / 1000UL;
  uint32_t days = totalSeconds / 86400UL;
  uint32_t hours = (totalSeconds % 86400UL) / 3600UL;
  uint32_t minutes = (totalSeconds % 3600UL) / 60UL;
  return String(days) + " d " + String(hours) + " h " + String(minutes) + " min";
}

void lcdLine(uint8_t row, const String& text) {
  if (!lcdReady || lcd == nullptr || row >= LCD_ROWS) return;
  String out = text;
  if (out.length() > LCD_COLUMNS) out = out.substring(0, LCD_COLUMNS);
  while (out.length() < LCD_COLUMNS) out += ' ';
  lcd->setCursor(0, row);
  lcd->print(out);
}


void serialDivider() {
  Serial.println(F("============================================================"));
}

void printBootInfo() {
  serialDivider();
  Serial.println(F("HELTEC SMENOVY PANEL v0.8.1"));
  serialDivider();
  Serial.printf("[INFO] Chip: %s\n", ESP.getChipModel());
  Serial.printf("[INFO] Revize chipu: %d\n", ESP.getChipRevision());
  Serial.printf("[INFO] Pocet jader: %d\n", ESP.getChipCores());
  Serial.printf("[INFO] CPU: %u MHz\n", ESP.getCpuFreqMHz());
  Serial.printf("[INFO] Flash: %u MB\n", ESP.getFlashChipSize() / 1024U / 1024U);
  Serial.printf("[INFO] Volna RAM: %u B\n", ESP.getFreeHeap());
  Serial.printf("[INFO] I2C SDA/SCL: GPIO%d / GPIO%d\n", PIN_I2C_SDA, PIN_I2C_SCL);
  Serial.printf("[INFO] LED A/B/C: GPIO%d / GPIO%d / GPIO%d\n",
                PIN_LED_A, PIN_LED_B, PIN_LED_C);
  Serial.printf("[INFO] Tlacitka 1/2/3: GPIO%d / GPIO%d / GPIO%d\n",
                PIN_BUTTON_1, PIN_BUTTON_2, PIN_BUTTON_3);
  Serial.printf("[INFO] MAX98357 BCLK/LRC/DIN: GPIO%d / GPIO%d / GPIO%d\n",
                PIN_I2S_BCLK_RESERVED, PIN_I2S_LRC_RESERVED,
                PIN_I2S_DOUT_RESERVED);
  serialDivider();
}

uint8_t scanI2cBus() {
  Serial.println(F("[I2C] Hledam zarizeni..."));
  uint8_t firstFound = 0;
  uint8_t count = 0;

  for (uint8_t address = 1; address < 127; address++) {
    Wire.beginTransmission(address);
    uint8_t error = Wire.endTransmission();

    if (error == 0) {
      Serial.printf("[I2C] Nalezeno: 0x%02X\n", address);
      if (firstFound == 0) firstFound = address;
      count++;
    } else if (error == 4) {
      Serial.printf("[I2C] Neznama chyba: 0x%02X\n", address);
    }
  }

  if (count == 0) {
    Serial.println(F("[CHYBA] Na I2C nebylo nalezeno zadne zarizeni."));
  } else {
    Serial.printf("[I2C] Celkem nalezeno: %u\n", count);
  }
  return firstFound;
}

uint8_t batteryPercentFromVoltage(float voltage) {
  // Orientační převod pro běžný 1S Li-Ion článek. U 1S4P je napětí stejné.
  struct Point { float v; uint8_t p; };
  static const Point curve[] = {
    {3.30f, 0}, {3.50f, 7}, {3.60f, 15}, {3.70f, 30},
    {3.80f, 50}, {3.90f, 65}, {4.00f, 80}, {4.10f, 90},
    {4.20f, 100}
  };

  if (voltage <= curve[0].v) return curve[0].p;
  const size_t count = sizeof(curve) / sizeof(curve[0]);
  if (voltage >= curve[count - 1].v) return curve[count - 1].p;

  for (size_t i = 1; i < count; ++i) {
    if (voltage <= curve[i].v) {
      const float spanV = curve[i].v - curve[i - 1].v;
      const float ratio = (voltage - curve[i - 1].v) / spanV;
      const float percent = curve[i - 1].p + ratio * (curve[i].p - curve[i - 1].p);
      return static_cast<uint8_t>(constrain(static_cast<int>(roundf(percent)), 0, 100));
    }
  }
  return 0;
}

void updatePowerStatus(bool force = false) {
  if (!force && millis() - lastPowerUpdateMs < POWER_UPDATE_INTERVAL_MS) return;
  lastPowerUpdateMs = millis();

  // Zapnutí interního děliče baterie podle schématu Heltec V4.
  digitalWrite(PIN_BATTERY_ADC_CTRL, HIGH);
  delay(2);

  uint32_t batteryMvSum = 0;
  for (uint8_t i = 0; i < 12; ++i) {
    batteryMvSum += analogReadMilliVolts(PIN_BATTERY_ADC);
    delay(2);
  }
  digitalWrite(PIN_BATTERY_ADC_CTRL, LOW);

  const float adcMv = batteryMvSum / 12.0f;
  batteryVoltage = (adcMv * BATTERY_DIVIDER_FACTOR) / 1000.0f;
  batteryPercent = batteryPercentFromVoltage(batteryVoltage);

  uint32_t usbMvSum = 0;
  for (uint8_t i = 0; i < 8; ++i) {
    usbMvSum += analogReadMilliVolts(PIN_USB_SENSE);
    delay(1);
  }
  const uint16_t usbSenseMv = static_cast<uint16_t>(usbMvSum / 8UL);
  usbPowerPresent = usbSenseMv >= USB_PRESENT_THRESHOLD_MV;
}

String powerSourceText() {
  return usbPowerPresent ? "USB" : "Baterie";
}

bool initializeLcd() {
  Serial.println(F("[LCD] Inicializace LCD 20x4..."));
  detectedLcdAddress = scanI2cBus();

  if (detectedLcdAddress == 0) {
    lcdReady = false;
    Serial.println(F("[CHYBA] LCD nebylo nalezeno. Web a OTA pobezi dal."));
    return false;
  }

  if (detectedLcdAddress != 0x27 && detectedLcdAddress != 0x3F) {
    Serial.printf("[VAROVANI] Neobvykla LCD adresa: 0x%02X\n", detectedLcdAddress);
  }

  lcd = new LiquidCrystal_I2C(detectedLcdAddress, LCD_COLUMNS, LCD_ROWS);
  if (lcd == nullptr) {
    Serial.println(F("[CHYBA] Nepodarilo se vytvorit LCD objekt."));
    lcdReady = false;
    return false;
  }

  lcd->init();
  lcdReady = true;
  if (backlightOn) lcd->backlight();
  else lcd->noBacklight();
  lcd->clear();

  lcdLine(0, "SMENOVY PANEL");
  lcdLine(1, "LCD nalezeno");
  lcdLine(2, "Adresa 0x" + String(detectedLcdAddress, HEX));
  lcdLine(3, "Startuji system...");

  Serial.printf("[OK] LCD pripraveno na adrese 0x%02X\n", detectedLcdAddress);
  return true;
}

void printSerialStatus() {
  Serial.println();
  Serial.println(F("[STAV] --------------------------------------------"));
  Serial.printf("[STAV] Uptime: %s\n", uptimeString().c_str());
  Serial.printf("[STAV] Volna RAM: %u B\n", ESP.getFreeHeap());
  Serial.printf("[STAV] LCD: %s", lcdReady ? "OK" : "NENALEZENO");
  if (lcdReady) Serial.printf(" (0x%02X)", detectedLcdAddress);
  Serial.println();
  Serial.printf("[STAV] LCD stranka: %u/%u\n", currentPage + 1, PAGE_COUNT);
  Serial.printf("[STAV] Auto prepinani: %s\n",
                autoPageRotation ? "ZAPNUTO" : "VYPNUTO");
  Serial.printf("[STAV] Pocasi: %s, %.1f C\n",
                weather.valid ? weather.description.c_str() : "bez dat",
                weather.temperature);
  Serial.printf("[STAV] Svatek: %s\n",
                namedayValid ? todayNameday.c_str() : "bez dat");
  Serial.printf("[STAV] Baterie: %.2f V / %u %% / zdroj: %s\n",
                batteryVoltage, batteryPercent, powerSourceText().c_str());

  if (WiFi.status() == WL_CONNECTED) {
    Serial.printf("[STAV] WiFi: %s\n", WiFi.SSID().c_str());
    Serial.printf("[STAV] Signal: %d dBm\n", WiFi.RSSI());
    Serial.printf("[STAV] IP: %s\n", WiFi.localIP().toString().c_str());
  } else if (apMode) {
    Serial.printf("[STAV] Nouzovy AP: %s\n", AP_SSID);
    Serial.printf("[STAV] AP IP: %s\n", WiFi.softAPIP().toString().c_str());
  } else {
    Serial.println(F("[STAV] WiFi: offline"));
  }

  Serial.printf("[STAV] Cas: %s\n", timeValid ? "OK" : "CEKA SE");

  if (timeValid) {
    time_t now = time(nullptr);
    ShiftState shift = calculateShift(now);
    Serial.printf("[STAV] Datum/cas: %s\n", formatDateTime(now).c_str());
    Serial.printf("[STAV] Smena: %s\n", shiftName(shift.id).c_str());
    Serial.printf("[STAV] Konec: %s\n", formatDateTime(shift.end).c_str());
    Serial.printf("[STAV] Zbyva: %s\n", formatRemaining(shift.end, now).c_str());
  }

  Serial.printf("[STAV] Posledni udalost: %s\n", lastEvent.c_str());
  Serial.println(F("[STAV] --------------------------------------------"));
}


void showAlert(const String& line1,
               const String& line2,
               const String& line3,
               const String& line4,
               uint32_t durationMs);

void showCurrentShiftForTenSeconds() {
  if (!timeValid) {
    showAlert("CAS NENI DOSTUPNY", "Cekam na NTP", "", "", 10000UL);
    Serial.println(F("[TLACITKO 3] Cas zatim neni synchronizovan."));
    return;
  }

  const time_t now = time(nullptr);
  const ShiftState shift = calculateShift(now);

  showAlert(
    "AKTUALNI SMENA: " + shiftName(shift.id),
    "Konec: " + formatClock(shift.end),
    "Zbyva: " + formatRemaining(shift.end, now),
    formatDate(now),
    10000UL
  );

  Serial.printf("[TLACITKO 3] Zobrazena smena %s na 10 sekund.\n",
                shiftName(shift.id).c_str());
}

void startLedTest() {
  ledTestActive = true;
  ledTestUntilMs = millis() + LED_TEST_DURATION_MS;

  digitalWrite(PIN_LED_A, HIGH);
  digitalWrite(PIN_LED_B, HIGH);
  digitalWrite(PIN_LED_C, HIGH);

  showAlert("TEST LED", "A + B + C sviti", "Doba testu: 3 s", "", LED_TEST_DURATION_MS);
  Serial.println(F("[TLACITKO 2] Spusten test vsech LED na 3 sekundy."));
}

void handleButtonShortPress(uint8_t buttonNumber) {
  alertActive = false;

  switch (buttonNumber) {
    case 1:
      currentPage = (currentPage + PAGE_COUNT - 1) % PAGE_COUNT;
      lastPageSwitchMs = millis();
      renderLcdPage();
      lastEvent = "Tlacitko 1: predchozi stranka";
      Serial.printf("[TLACITKO 1] Kratky stisk -> predchozi stranka %u/%u\n",
                    currentPage + 1, PAGE_COUNT);
      break;

    case 2:
      currentPage = (currentPage + 1) % PAGE_COUNT;
      lastPageSwitchMs = millis();
      renderLcdPage();
      lastEvent = "Tlacitko 2: dalsi stranka";
      Serial.printf("[TLACITKO 2] Kratky stisk -> dalsi stranka %u/%u\n",
                    currentPage + 1, PAGE_COUNT);
      break;

    case 3:
      showCurrentShiftForTenSeconds();
      lastEvent = "Tlacitko 3: aktualni smena";
      break;
  }
}

void handleButtonLongPress(uint8_t buttonNumber) {
  switch (buttonNumber) {
    case 1:
      autoPageRotation = !autoPageRotation;
      lastPageSwitchMs = millis();
      showAlert(
        "AUTO PREPINANI",
        autoPageRotation ? "ZAPNUTO" : "VYPNUTO",
        "",
        "",
        2500UL
      );
      lastEvent = autoPageRotation
                    ? "Automaticke prepinani zapnuto"
                    : "Automaticke prepinani vypnuto";
      Serial.printf("[TLACITKO 1] Dlouhy stisk -> auto prepinani %s\n",
                    autoPageRotation ? "ZAPNUTO" : "VYPNUTO");
      break;

    case 2:
      startLedTest();
      lastEvent = "Spusten test LED";
      break;

    case 3:
      setBacklight(!backlightOn);
      showAlert(
        "PODSVICENI LCD",
        backlightOn ? "ZAPNUTO" : "VYPNUTO",
        "",
        "",
        2500UL
      );
      lastEvent = backlightOn
                    ? "Podsviceni zapnuto"
                    : "Podsviceni vypnuto";
      Serial.printf("[TLACITKO 3] Dlouhy stisk -> podsviceni %s\n",
                    backlightOn ? "ZAPNUTO" : "VYPNUTO");
      break;
  }
}

void updateButton(ButtonState& button, uint8_t buttonNumber) {
  const bool reading = digitalRead(button.pin);

  if (reading != button.lastReading) {
    button.lastDebounceMs = millis();
    button.lastReading = reading;
  }

  if (millis() - button.lastDebounceMs < BUTTON_DEBOUNCE_MS) {
    return;
  }

  if (reading != button.stableState) {
    button.stableState = reading;

    if (button.stableState == LOW) {
      button.pressedAtMs = millis();
      button.longPressHandled = false;
      Serial.printf("[TLACITKO %u] Stisknuto.\n", buttonNumber);
    } else {
      const uint32_t heldMs = millis() - button.pressedAtMs;
      Serial.printf("[TLACITKO %u] Uvolneno po %u ms.\n",
                    buttonNumber, heldMs);

      if (!button.longPressHandled) {
        handleButtonShortPress(buttonNumber);
      }
    }
  }

  if (button.stableState == LOW &&
      !button.longPressHandled &&
      millis() - button.pressedAtMs >= BUTTON_LONG_PRESS_MS) {
    button.longPressHandled = true;
    handleButtonLongPress(buttonNumber);
  }
}

void updateButtons() {
  updateButton(button1, 1);
  updateButton(button2, 2);
  updateButton(button3, 3);
}


String jsonStringValue(const String& json, const String& key) {
  const String token = "\"" + key + "\"";
  int pos = json.indexOf(token);
  if (pos < 0) return "";

  pos = json.indexOf(':', pos + token.length());
  if (pos < 0) return "";

  pos++;
  while (pos < static_cast<int>(json.length()) &&
         (json[pos] == ' ' || json[pos] == '\t' || json[pos] == '\r' || json[pos] == '\n')) {
    pos++;
  }

  if (pos >= static_cast<int>(json.length()) || json[pos] != '"') return "";
  pos++;

  String value;
  bool escaped = false;
  for (; pos < static_cast<int>(json.length()); pos++) {
    const char c = json[pos];

    if (escaped) {
      switch (c) {
        case 'n': value += '\n'; break;
        case 'r': value += '\r'; break;
        case 't': value += '\t'; break;
        case '"': value += '"'; break;
        case '\\': value += '\\'; break;
        default: value += c; break;
      }
      escaped = false;
      continue;
    }

    if (c == '\\') {
      escaped = true;
      continue;
    }

    if (c == '"') break;
    value += c;
  }

  return value;
}

bool jsonNumberValue(const String& json, const String& key, float& value) {
  const String token = "\"" + key + "\"";
  int pos = json.indexOf(token);
  if (pos < 0) return false;

  pos = json.indexOf(':', pos + token.length());
  if (pos < 0) return false;

  pos++;
  while (pos < static_cast<int>(json.length()) &&
         (json[pos] == ' ' || json[pos] == '\t' || json[pos] == '\r' || json[pos] == '\n')) {
    pos++;
  }

  int end = pos;
  while (end < static_cast<int>(json.length())) {
    const char c = json[end];
    if ((c >= '0' && c <= '9') || c == '-' || c == '+' || c == '.' || c == 'e' || c == 'E') {
      end++;
    } else {
      break;
    }
  }

  if (end <= pos) return false;
  value = json.substring(pos, end).toFloat();
  return true;
}

String weatherDescription(int code) {
  if (code == 0) return "Jasno";
  if (code == 1) return "Prevl. jasno";
  if (code == 2) return "Polojasno";
  if (code == 3) return "Zatazeno";
  if (code == 45 || code == 48) return "Mlha";
  if (code == 51 || code == 53 || code == 55) return "Mrholeni";
  if (code == 56 || code == 57) return "Namrz. mrholeni";
  if (code == 61 || code == 63 || code == 65) return "Dest";
  if (code == 66 || code == 67) return "Namrzajici dest";
  if (code == 71 || code == 73 || code == 75 || code == 77) return "Snezeni";
  if (code == 80 || code == 81 || code == 82) return "Destove prehanky";
  if (code == 85 || code == 86) return "Snehove prehanky";
  if (code == 95) return "Bourka";
  if (code == 96 || code == 99) return "Bourka s kroupami";
  return "Nezname pocasi";
}

String weatherDescriptionWeb(int code) {
  if (code == 0) return "Jasno";
  if (code == 1) return "Převážně jasno";
  if (code == 2) return "Polojasno";
  if (code == 3) return "Zataženo";
  if (code == 45 || code == 48) return "Mlha";
  if (code == 51 || code == 53 || code == 55) return "Mrholení";
  if (code == 56 || code == 57) return "Namrzající mrholení";
  if (code == 61 || code == 63 || code == 65) return "Déšť";
  if (code == 66 || code == 67) return "Namrzající déšť";
  if (code == 71 || code == 73 || code == 75 || code == 77) return "Sněžení";
  if (code == 80 || code == 81 || code == 82) return "Dešťové přeháňky";
  if (code == 85 || code == 86) return "Sněhové přeháňky";
  if (code == 95) return "Bouřka";
  if (code == 96 || code == 99) return "Bouřka s kroupami";
  return "Neznámé počasí";
}

String oneDecimal(float value) {
  return String(value, 1);
}

bool httpsGet(const String& url, String& payload) {
  if (WiFi.status() != WL_CONNECTED) {
    Serial.println(F("[HTTP] Wi-Fi neni pripojena."));
    return false;
  }

  WiFiClientSecure secureClient;
  secureClient.setInsecure();

  HTTPClient http;
  http.setConnectTimeout(8000);
  http.setTimeout(10000);
  http.useHTTP10(true);

  if (!http.begin(secureClient, url)) {
    Serial.println(F("[HTTP] Nelze otevrit URL."));
    return false;
  }

  http.addHeader("User-Agent", "Heltec-Smenovy-Panel/0.7");
  const int httpCode = http.GET();

  if (httpCode != HTTP_CODE_OK) {
    Serial.printf("[HTTP] Chyba odpovedi: %d\n", httpCode);
    http.end();
    return false;
  }

  payload = http.getString();
  http.end();
  return payload.length() > 0;
}

bool updateWeather() {
  String url =
    "https://api.open-meteo.com/v1/forecast"
    "?latitude=" + String(WEATHER_LATITUDE, 5) +
    "&longitude=" + String(WEATHER_LONGITUDE, 5) +
    "&current=temperature_2m,relative_humidity_2m,apparent_temperature,weather_code,wind_speed_10m"
    "&timezone=Europe%2FPrague";

  String payload;
  Serial.println(F("[POCASI] Stahuji data pro Mstetice..."));

  if (!httpsGet(url, payload)) {
    Serial.println(F("[POCASI] Stazeni selhalo."));
    return false;
  }

  // Open-Meteo vrací před objektem "current" také objekt
  // "current_units". Původní parser proto mohl najít například
  // "temperature_2m":"°C" místo skutečné číselné hodnoty.
  // Zpracujeme pouze část JSON od objektu "current".
  const int currentObjectPos = payload.indexOf("\"current\":");
  if (currentObjectPos < 0) {
    Serial.println(F("[POCASI] V odpovedi chybi objekt current."));
    Serial.println(payload.substring(0, 700));
    return false;
  }

  const String currentJson = payload.substring(currentObjectPos);

  float temperature = 0.0f;
  float apparent = 0.0f;
  float humidity = 0.0f;
  float wind = 0.0f;
  float code = -1.0f;

  const bool ok =
    jsonNumberValue(currentJson, "temperature_2m", temperature) &&
    jsonNumberValue(currentJson, "apparent_temperature", apparent) &&
    jsonNumberValue(currentJson, "relative_humidity_2m", humidity) &&
    jsonNumberValue(currentJson, "wind_speed_10m", wind) &&
    jsonNumberValue(currentJson, "weather_code", code);

  if (!ok) {
    Serial.println(F("[POCASI] Objekt current nema ocekavana ciselna data."));
    Serial.println(currentJson.substring(0, 700));
    return false;
  }

  weather.valid = true;
  weather.temperature = temperature;
  weather.apparentTemperature = apparent;
  weather.humidity = humidity;
  weather.windSpeed = wind;
  weather.weatherCode = static_cast<int>(code);
  weather.description = weatherDescription(weather.weatherCode);
  weather.updatedAt = timeValid ? time(nullptr) : 0;

  Serial.printf("[POCASI] %s, %.1f C, pocitove %.1f C, vlhkost %.0f %%, vitr %.1f km/h\n",
                weather.description.c_str(),
                weather.temperature,
                weather.apparentTemperature,
                weather.humidity,
                weather.windSpeed);
  return true;
}

bool updateNameday() {
  if (!timeValid) {
    Serial.println(F("[SVATEK] Cas neni synchronizovan."));
    return false;
  }

  const time_t now = time(nullptr);
  struct tm t {};
  localtime_r(&now, &t);

  char dateBuffer[16];
  snprintf(dateBuffer, sizeof(dateBuffer), "%04d-%02d-%02d",
           t.tm_year + 1900, t.tm_mon + 1, t.tm_mday);

  const String url = "https://svatkyapi.cz/api/day/" + String(dateBuffer);
  String payload;

  Serial.printf("[SVATEK] Stahuji svatek pro %s...\n", dateBuffer);

  if (!httpsGet(url, payload)) {
    Serial.println(F("[SVATEK] Stazeni selhalo."));
    return false;
  }

  String name = jsonStringValue(payload, "name");

  // Záloha pro případ, že API vrátí pole nebo alternativní klíč.
  if (name.length() == 0) name = jsonStringValue(payload, "nameday");
  if (name.length() == 0) name = jsonStringValue(payload, "svatek");

  if (name.length() == 0) {
    Serial.println(F("[SVATEK] Jmeno nebylo v odpovedi nalezeno."));
    Serial.println(payload.substring(0, 500));
    return false;
  }

  todayNameday = name;
  namedayValid = true;
  namedayUpdatedAt = now;

  Serial.printf("[SVATEK] Dnes ma svatek: %s\n", todayNameday.c_str());
  return true;
}

void maintainOnlineData() {
  if (WiFi.status() != WL_CONNECTED) return;

  const uint32_t nowMs = millis();

  const uint32_t weatherInterval =
    weather.valid ? WEATHER_UPDATE_INTERVAL_MS : 60UL * 1000UL;

  if (!weatherFirstAttemptDone ||
      nowMs - lastWeatherUpdateMs >= weatherInterval) {
    weatherFirstAttemptDone = true;
    lastWeatherUpdateMs = nowMs;
    updateWeather();
  }

  if (timeValid &&
      (!namedayFirstAttemptDone ||
       nowMs - lastNamedayUpdateMs >= NAMEDAY_UPDATE_INTERVAL_MS)) {
    namedayFirstAttemptDone = true;
    lastNamedayUpdateMs = nowMs;
    updateNameday();
  }
}

void buzzerSet(bool on) {
  digitalWrite(PIN_BUZZER, on ? BUZZER_ACTIVE_LEVEL : !BUZZER_ACTIVE_LEVEL);
}

void buzzerBeep(uint32_t onMs = 120, uint32_t offMs = 80) {
  if (!buzzerEnabled) return;
  buzzerSet(true);
  delay(onMs);
  buzzerSet(false);
  if (offMs > 0) delay(offMs);
}

void buzzerPatternStartup() {
  if (!buzzerEnabled) return;
  buzzerBeep(90, 70);
  buzzerBeep(90, 0);
}

void buzzerPatternMessage() {
  if (!buzzerEnabled) return;
  buzzerBeep(120, 100);
  buzzerBeep(120, 0);
}

void buzzerPatternMessageCleared() {
  if (!buzzerEnabled) return;
  buzzerBeep(70, 0);
}

void buzzerPatternShiftChange() {
  if (!buzzerEnabled) return;
  buzzerBeep(150, 120);
  buzzerBeep(150, 120);
  buzzerBeep(300, 0);
}

void buzzerPatternError() {
  if (!buzzerEnabled) return;
  buzzerBeep(350, 120);
  buzzerBeep(350, 0);
}

void buzzerTest() {
  Serial.println(F("[BZUCAK] Test aktivniho bzucaku."));
  buzzerPatternStartup();
  delay(120);
  buzzerPatternMessage();
  delay(120);
  buzzerPatternShiftChange();
}

void setBacklight(bool enabled) {
  backlightOn = enabled;
  preferences.putBool("backlight", backlightOn);
  if (lcdReady) {
    if (enabled) lcd->backlight();
    else lcd->noBacklight();
  }
}

void updateShiftLeds(const ShiftState& shift) {
  if (ledTestActive) return;

  digitalWrite(PIN_LED_A, shift.id == SHIFT_A ? HIGH : LOW);
  digitalWrite(PIN_LED_B, shift.id == SHIFT_B ? HIGH : LOW);
  digitalWrite(PIN_LED_C, shift.id == SHIFT_C ? HIGH : LOW);
}

void showAlert(const String& line1, const String& line2,
               const String& line3, const String& line4,
               uint32_t durationMs = 60000UL) {
  alertActive = true;
  alertUntilMs = millis() + durationMs;
  lastEvent = line1 + " / " + line2;
  lcdLine(0, line1);
  lcdLine(1, line2);
  lcdLine(2, line3);
  lcdLine(3, line4);
}

void renderLcdPage() {
  if (!lcdReady || alertActive) return;

  // Aktivní vlastní zpráva má přednost před všemi běžnými stránkami.
  if (customMessageActive && customMessage.length() > 0) {
    showCustomMessageOnLcd();
    return;
  }

  if (!timeValid) {
    lcdLine(0, "SMENOVY PANEL");
    lcdLine(1, "Cekam na cas...");
    lcdLine(2, WiFi.status() == WL_CONNECTED ? "WiFi pripojeno" : "WiFi offline");
    lcdLine(3, apMode ? WiFi.softAPIP().toString() : WiFi.localIP().toString());
    return;
  }

  const time_t now = time(nullptr);
  const ShiftState shift = calculateShift(now);
  updateShiftLeds(shift);

  switch (currentPage) {
    case 0:
      lcdLine(0, formatDate(now) + " " + formatClock(now));
      lcdLine(1, "AKTUALNI SMENA: " + shiftName(shift.id));
      lcdLine(2, "KONEC: " + formatDateTime(shift.end).substring(0, 16));
      lcdLine(3, "ZBYVA: " + formatRemaining(shift.end, now));
      break;

    case 1: {
      const ShiftState nextShift = calculateShift(shift.end + 60);
      const ShiftState afterNext = calculateShift(nextShift.end + 60);
      lcdLine(0, "SMENOVY PREHLED");
      lcdLine(1, "Dnes: " + shiftName(shift.id));
      lcdLine(2, "Zitra: " + shiftName(nextShift.id));
      lcdLine(3, "Potom: " + shiftName(afterNext.id));
      break;
    }

    case 2:
      lcdLine(0, "POCASI MSTETICE");
      if (weather.valid) {
        lcdLine(1, weather.description);
        lcdLine(2, oneDecimal(weather.temperature) + " C  vlh. " +
                   String(static_cast<int>(roundf(weather.humidity))) + " %");
        lcdLine(3, "Vitr " + oneDecimal(weather.windSpeed) + " km/h");
      } else {
        lcdLine(1, "Cekam na data...");
        lcdLine(2, WiFi.status() == WL_CONNECTED ? "Internet pripojen" : "WiFi offline");
        lcdLine(3, "");
      }
      break;

    case 3:
      lcdLine(0, "DNESNI SVATEK");
      lcdLine(1, namedayValid ? todayNameday : "Cekam na data...");
      lcdLine(2, "Datum: " + formatDate(now));
      lcdLine(3, "Stridani v 06:00");
      break;

    case 4:
      lcdLine(0, "STAV ZARIZENI");
      lcdLine(1, WiFi.status() == WL_CONNECTED ? "WiFi: pripojeno" : "WiFi: offline");
      lcdLine(2, "IP: " + (apMode ? WiFi.softAPIP().toString() : WiFi.localIP().toString()));
      lcdLine(3, "Uptime " + uptimeString());
      break;

    default:
      updatePowerStatus();
      lcdLine(0, "NAPAJENI");
      lcdLine(1, "Baterie: " + String(batteryPercent) + " %");
      lcdLine(2, "Napeti: " + String(batteryVoltage, 2) + " V");
      lcdLine(3, "Zdroj: " + powerSourceText());
      break;
  }
}

void checkScheduledAlerts() {
  if (!timeValid) return;

  const time_t now = time(nullptr);
  struct tm t {};
  localtime_r(&now, &t);

  if (t.tm_hour == 14 && t.tm_min == 0 && lastAlertDayOfYear14 != t.tm_yday) {
    lastAlertDayOfYear14 = t.tm_yday;
    showAlert(
      "NOCTNI A SPOJOVA",
      "SLUZBA MA CAS",
      "NA ODPOCINEK",
      "14:00",
      120000UL
    );
  }

  if (t.tm_hour == 22 && t.tm_min == 0 && lastAlertDayOfYear22 != t.tm_yday) {
    lastAlertDayOfYear22 = t.tm_yday;
    showAlert(
      "DENNI SLUZBA",
      "MA ODPOCINEK",
      "NASTUPUJE NOCNI",
      "22:00",
      120000UL
    );
  }
}

// ============================================================
//                         WIFI A ČAS
// ============================================================

bool connectToNetwork(const char* ssid, const char* password, uint32_t timeoutMs) {
  Serial.printf("[WIFI] Pripojuji se k: %s\n", ssid);
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.persistent(false);
  WiFi.begin(ssid, password);

  const uint32_t started = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - started < timeoutMs) {
    Serial.print('.');
    delay(250);
  }
  Serial.println();

  if (WiFi.status() == WL_CONNECTED) {
    Serial.printf("[OK] WiFi pripojeno: %s\n", ssid);
    Serial.printf("[OK] IP: %s\n", WiFi.localIP().toString().c_str());
    Serial.printf("[OK] RSSI: %d dBm\n", WiFi.RSSI());
    return true;
  }

  Serial.printf("[CHYBA] Pripojeni k %s selhalo.\n", ssid);
  return false;
}

void startFallbackAp() {
  Serial.println(F("[WIFI] Spoustim nouzovy AP..."));
  WiFi.disconnect(true);
  delay(200);
  WiFi.mode(WIFI_AP_STA);
  apMode = WiFi.softAP(AP_SSID, AP_PASS);
  lastEvent = apMode ? "Spuštěn nouzový AP" : "Chyba nouzového AP";
  if (apMode) {
    Serial.printf("[OK] AP SSID: %s\n", AP_SSID);
    Serial.printf("[OK] AP IP: %s\n", WiFi.softAPIP().toString().c_str());
  } else {
    Serial.println(F("[CHYBA] Nouzovy AP se nepodarilo spustit."));
  }
}

void connectWiFi() {
  apMode = false;

  if (connectToNetwork(WIFI1_SSID, WIFI1_PASS, 10000UL)) {
    lastEvent = "Připojeno k Wi-Fi Hasiči";
    return;
  }

  WiFi.disconnect(true);
  delay(300);

  if (connectToNetwork(WIFI2_SSID, WIFI2_PASS, 10000UL)) {
    lastEvent = "Připojeno k Wi-Fi Internet98";
    return;
  }

  startFallbackAp();
}

void configureClock() {
  Serial.println(F("[NTP] Spoustim synchronizaci casu..."));
  configTzTime(TZ_CZECH, NTP1, NTP2, NTP3);
}

void maintainConnectivity() {
  if (millis() - lastWifiCheckMs < 30000UL) return;
  lastWifiCheckMs = millis();

  if (WiFi.status() != WL_CONNECTED && !apMode) {
    connectWiFi();
    configureClock();
  }

  timeValid = isTimeValid();

  if (!timeValid && WiFi.status() == WL_CONNECTED &&
      millis() - lastNtpRetryMs > 60000UL) {
    lastNtpRetryMs = millis();
    configureClock();
  }
}

// ============================================================
//                           STATISTIKY
// ============================================================

struct YearStats {
  int year = 0;
  int countA = 0;
  int countB = 0;
  int countC = 0;
  int weekendA = 0;
  int weekendB = 0;
  int weekendC = 0;
};

// Explicitní prototyp je nutný kvůli Arduino preprocesoru,
// který jinak může prototyp této funkce vložit před definici YearStats.
YearStats calculateYearStats(int year);

YearStats calculateYearStats(int year) {
  YearStats stats;
  stats.year = year;

  time_t cursor = makeLocalTime(year, 1, 1, 6, 0, 0);
  const time_t end = makeLocalTime(year + 1, 1, 1, 6, 0, 0);

  while (cursor < end) {
    ShiftState s = calculateShift(cursor + 60);
    struct tm t {};
    localtime_r(&cursor, &t);
    const bool weekend = (t.tm_wday == 0 || t.tm_wday == 6);

    if (s.id == SHIFT_A) {
      stats.countA++;
      if (weekend) stats.weekendA++;
    } else if (s.id == SHIFT_B) {
      stats.countB++;
      if (weekend) stats.weekendB++;
    } else {
      stats.countC++;
      if (weekend) stats.weekendC++;
    }

    // Posun přes kalendářní poledne, aby byl odolný proti změně DST.
    time_t nextNoon = makeLocalTime(t.tm_year + 1900, t.tm_mon + 1, t.tm_mday, 12, 0, 0)
                    + 24L * 60L * 60L;
    struct tm next {};
    localtime_r(&nextNoon, &next);
    cursor = makeLocalTime(next.tm_year + 1900, next.tm_mon + 1, next.tm_mday, 6, 0, 0);
  }

  return stats;
}

// ============================================================
//                           WEB
// ============================================================

String commonCss() {
  return R"CSS(
:root{color-scheme:dark;--bg:#0b1220;--card:#151f31;--muted:#9fb0c8;--accent:#4ea1ff;--good:#35d07f;--warn:#ffd166;--bad:#ff5d73}
*{box-sizing:border-box}body{margin:0;background:var(--bg);color:#f5f7fb;font-family:system-ui,-apple-system,Segoe UI,Roboto,sans-serif}
.wrap{max-width:760px;margin:auto;padding:16px}.head{display:flex;justify-content:space-between;align-items:center;gap:12px;margin-bottom:14px}
h1{font-size:1.35rem;margin:0}h2{font-size:1.05rem;margin:0 0 10px}.muted{color:var(--muted)}
.grid{display:grid;grid-template-columns:repeat(2,minmax(0,1fr));gap:12px}.card{background:var(--card);border-radius:18px;padding:16px;box-shadow:0 8px 24px #0004}
.big{font-size:3.4rem;font-weight:800;line-height:1}.value{font-size:1.2rem;font-weight:700;margin-top:5px}
.full{grid-column:1/-1}.btns{display:grid;grid-template-columns:repeat(2,minmax(0,1fr));gap:10px}
button,.button{border:0;border-radius:13px;padding:13px;background:#263653;color:#fff;font-weight:700;text-decoration:none;text-align:center;font-size:.95rem}
button.primary,.button.primary{background:var(--accent)}button.danger{background:var(--bad)}input,select,textarea{width:100%;padding:12px;border-radius:11px;border:1px solid #34445f;background:#0f1929;color:white}textarea{min-height:110px;resize:vertical;font:inherit}
.row{display:flex;gap:10px;align-items:center}.pill{padding:7px 11px;border-radius:999px;background:#21314b;font-size:.85rem}
nav{display:flex;gap:8px;overflow:auto;margin-bottom:12px}nav a{white-space:nowrap;color:white;text-decoration:none;padding:9px 12px;background:#17243a;border-radius:12px}
table{width:100%;border-collapse:collapse}td,th{padding:9px 5px;border-bottom:1px solid #29364b;text-align:left}
.status-dot{width:10px;height:10px;border-radius:50%;display:inline-block;background:var(--good);margin-right:7px}
@media(max-width:520px){.grid{grid-template-columns:1fr}.full{grid-column:auto}.btns{grid-template-columns:1fr}.big{font-size:3rem}}
)CSS";
}

String pageHeader(const String& title) {
  String html;
  html.reserve(1800);
  html += F("<!doctype html><html lang='cs'><head><meta charset='utf-8'>");
  html += F("<meta name='viewport' content='width=device-width,initial-scale=1,viewport-fit=cover'>");
  html += "<title>" + htmlEscape(title) + "</title><style>" + commonCss() + "</style></head><body><div class='wrap'>";
  html += F("<div class='head'><div><h1>Směnový panel</h1><div class='muted'>Heltec V4</div></div>");
  html += "<span class='pill'><span class='status-dot'></span>" +
          String(WiFi.status() == WL_CONNECTED ? "Online" : (apMode ? "AP režim" : "Offline")) +
          "</span></div>";
  html += F("<nav><a href='/'>Přehled</a><a href='/stats'>Statistiky</a><a href='/settings'>Nastavení</a><a href='/update'>Aktualizace</a></nav>");
  return html;
}

String pageFooter() {
  return F("</div></body></html>");
}

void handleRoot() {
  const time_t now = time(nullptr);
  const ShiftState shift = calculateShift(now);
  ShiftState next = calculateShift(shift.end + 60);

  String html = pageHeader("Směnový panel");
  html.reserve(7000);

  html += F("<div class='grid'>");

  html += F("<section class='card'><div class='muted'>Aktuální směna</div>");
  html += "<div class='big'>" + shiftName(shift.id) + "</div>";
  html += "<div class='muted'>Další směna: " + shiftName(next.id) + "</div></section>";

  html += F("<section class='card'><div class='muted'>Do konce směny</div>");
  html += "<div class='value' id='remaining'>" + formatRemaining(shift.end, now) + "</div>";
  html += "<div class='muted'>Konec " + formatDateTime(shift.end) + "</div></section>";

  html += F("<section class='card'><div class='muted'>Počasí – Mstětice</div>");
  if (weather.valid) {
    html += "<div class='value'>" + oneDecimal(weather.temperature) + " °C</div>";
    html += "<div class='muted'>" + htmlEscape(weatherDescriptionWeb(weather.weatherCode)) +
            " · pocitově " + oneDecimal(weather.apparentTemperature) + " °C</div>";
    html += "<div class='muted'>Vlhkost " + String(static_cast<int>(roundf(weather.humidity))) +
            " % · vítr " + oneDecimal(weather.windSpeed) + " km/h</div>";
  } else {
    html += F("<div class='value'>Čekám na data</div><div class='muted'>Open-Meteo</div>");
  }
  html += F("</section>");

  html += F("<section class='card'><div class='muted'>Dnešní svátek</div>");
  html += "<div class='value'>" + htmlEscape(namedayValid ? todayNameday : String("Čekám na data")) + "</div>";
  html += "<div class='muted'>" + formatDate(now) + "</div></section>";

  html += F("<section class='card full'><h2>Aktuální stav</h2><table>");
  html += "<tr><td>Datum a čas</td><td id='clock'>" + formatDateTime(now) + "</td></tr>";
  html += "<tr><td>Wi-Fi</td><td>" +
          htmlEscape(WiFi.status() == WL_CONNECTED ? WiFi.SSID() : String(AP_SSID)) + "</td></tr>";
  html += "<tr><td>IP adresa</td><td>" +
          (apMode ? WiFi.softAPIP().toString() : WiFi.localIP().toString()) + "</td></tr>";
  updatePowerStatus();
  html += "<tr><td>Baterie</td><td><span id='batteryPercent'>" + String(batteryPercent) +
          "</span> %</td></tr>";
  html += "<tr><td>Napětí baterie</td><td><span id='batteryVoltage'>" +
          String(batteryVoltage, 2) + "</span> V</td></tr>";
  html += "<tr><td>Zdroj napájení</td><td id='powerSource'>" +
          powerSourceText() + "</td></tr>";
  html += "<tr><td>Poslední událost</td><td>" + htmlEscape(lastEvent) + "</td></tr>";
  html += F("</table></section>");

  html += F("<section class='card full'><h2>Vlastní zpráva na displeji</h2>");
  html += F("<p class='muted'>Zpráva se zobrazí přednostně na LCD a zůstane tam, dokud ji nesmažeš. Maximálně 240 znaků.</p>");
  html += F("<form method='POST' action='/api/message'>");
  html += "<textarea name='message' maxlength='240' placeholder='Napiš zprávu pro LCD...' required>" +
          htmlEscape(customMessage) + "</textarea><br><br>";
  html += F("<div class='btns'><button class='primary' type='submit'>Zobrazit zprávu</button>");
  html += F("<button class='danger' type='button' onclick=\"clearMessage()\">Smazat zprávu</button></div></form>");
  if (customMessageActive && customMessage.length() > 0) {
    html += "<p><strong>Aktivní zpráva:</strong> " + htmlEscape(customMessage) + "</p>";
  } else {
    html += F("<p class='muted'>Momentálně není aktivní žádná vlastní zpráva.</p>");
  }
  html += F("</section>");

  html += F("<section class='card full'><h2>Rychlé ovládání</h2><div class='btns'>");
  html += F("<button class='primary' onclick=\"act('info')\">Zobrazit směnu na LCD</button>");
  html += F("<button onclick=\"act('next')\">Další stránka LCD</button>");
  html += F("<button onclick=\"act('light')\">Podsvícení LCD</button>");
  html += F("<button onclick=\"act('wifi')\">Znovu připojit Wi-Fi</button>");
  html += F("<button onclick=\"act('buzzer')\">Test bzučáku</button>");
  html += F("</div></section>");

  html += F("<section class='card full'><h2>Dnešní plán</h2><table>");
  html += F("<tr><th>Čas</th><th>Událost</th></tr>");
  html += F("<tr><td>14:00</td><td>Odpočinek noční a spojové služby</td></tr>");
  html += F("<tr><td>22:00</td><td>Odpočinek denní služby, nástup noční</td></tr>");
  html += F("</table></section></div>");

  html += R"JS(
<script>
async function act(name){
  const r=await fetch('/api/action?name='+encodeURIComponent(name),{method:'POST'});
  const j=await r.json();
  if(!j.ok) alert(j.message||'Akce selhala');
}
async function clearMessage(){
  if(!confirm('Opravdu smazat zprávu z displeje?')) return;
  const r=await fetch('/api/message/clear',{method:'POST'});
  const j=await r.json();
  if(j.message) alert(j.message);
  location.reload();
}
setInterval(async()=>{
  try{
    const r=await fetch('/api/status',{cache:'no-store'});
    const j=await r.json();
    document.getElementById('clock').textContent=j.now;
    document.getElementById('remaining').textContent=j.remaining;
    document.getElementById('batteryPercent').textContent=j.batteryPercent;
    document.getElementById('batteryVoltage').textContent=j.batteryVoltage;
    document.getElementById('powerSource').textContent=j.powerSource;
  }catch(e){}
},5000);
</script>
)JS";

  html += pageFooter();
  server.send(200, "text/html; charset=utf-8", html);
}

void handleStats() {
  int year = 2026;
  if (timeValid) {
    time_t now = time(nullptr);
    struct tm t {};
    localtime_r(&now, &t);
    year = t.tm_year + 1900;
  }
  if (server.hasArg("year")) {
    const int requested = server.arg("year").toInt();
    if (requested >= 2020 && requested <= 2100) year = requested;
  }

  const YearStats stats = calculateYearStats(year);

  String html = pageHeader("Statistiky směn");
  html.reserve(5000);
  html += F("<div class='grid'>");
  html += "<section class='card'><div class='muted'>Směna A</div><div class='big'>" + String(stats.countA) + "</div><div class='muted'>" + String(stats.countA * 24) + " hodin</div></section>";
  html += "<section class='card'><div class='muted'>Směna B</div><div class='big'>" + String(stats.countB) + "</div><div class='muted'>" + String(stats.countB * 24) + " hodin</div></section>";
  html += "<section class='card'><div class='muted'>Směna C</div><div class='big'>" + String(stats.countC) + "</div><div class='muted'>" + String(stats.countC * 24) + " hodin</div></section>";
  html += "<section class='card'><div class='muted'>Celkem v roce</div><div class='big'>" + String(stats.countA + stats.countB + stats.countC) + "</div><div class='muted'>24h směn</div></section>";

  html += F("<section class='card full'><h2>Víkendové směny</h2><table>");
  html += "<tr><th>Směna</th><th>Počet</th><th>Hodin</th></tr>";
  html += "<tr><td>A</td><td>" + String(stats.weekendA) + "</td><td>" + String(stats.weekendA * 24) + "</td></tr>";
  html += "<tr><td>B</td><td>" + String(stats.weekendB) + "</td><td>" + String(stats.weekendB * 24) + "</td></tr>";
  html += "<tr><td>C</td><td>" + String(stats.weekendC) + "</td><td>" + String(stats.weekendC * 24) + "</td></tr>";
  html += F("</table></section>");

  html += F("<section class='card full'><h2>Vybrat rok</h2><form method='get' class='row'>");
  html += "<input type='number' name='year' min='2020' max='2100' value='" + String(year) + "'>";
  html += F("<button class='primary' type='submit'>Zobrazit</button></form></section></div>");
  html += pageFooter();
  server.send(200, "text/html; charset=utf-8", html);
}

void handleSettings() {
  String html = pageHeader("Nastavení");
  html.reserve(4000);
  html += F("<div class='grid'><section class='card full'><h2>Displej</h2>");
  html += "<p>Obrazovky LCD se automaticky přepínají každých 10 sekund.</p><p>Podsvícení je nyní <strong>" + String(backlightOn ? "zapnuté" : "vypnuté") + "</strong>.</p>";
  html += F("<button class='primary' onclick=\"act('light')\">Přepnout podsvícení</button></section>");

  html += F("<section class='card full'><h2>Směnový kalendář</h2><table>");
  html += F("<tr><td>Pořadí</td><td>C → A → B</td></tr>");
  html += F("<tr><td>Délka směny</td><td>24 hodin</td></tr>");
  html += F("<tr><td>Střídání</td><td>06:00</td></tr>");
  html += F("<tr><td>Reference</td><td>1. 1. 2026 06:00 = C</td></tr>");
  html += F("</table></section>");

  html += F("<section class='card full'><h2>Servis</h2><div class='btns'>");
  html += F("<button onclick=\"act('wifi')\">Obnovit Wi-Fi</button>");
  html += F("<button class='danger' onclick=\"if(confirm('Opravdu restartovat zařízení?'))act('restart')\">Restart zařízení</button>");
  html += F("</div><p class='muted'>Budoucí MAX98357A: BCLK GPIO41, LRC GPIO42, DIN GPIO45.</p></section></div>");

  html += R"JS(
<script>
async function act(name){
 const r=await fetch('/api/action?name='+encodeURIComponent(name),{method:'POST'});
 const j=await r.json();
 if(j.message) alert(j.message);
 if(name==='light') location.reload();
}
async function clearMessage(){
 if(!confirm('Opravdu smazat zprávu z displeje?')) return;
 const r=await fetch('/api/message/clear',{method:'POST'});
 const j=await r.json();
 if(j.message) alert(j.message);
 location.reload();
}
</script>
)JS";
  html += pageFooter();
  server.send(200, "text/html; charset=utf-8", html);
}

void handleSetMessage() {
  if (!server.hasArg("message")) {
    server.send(400, "text/plain; charset=utf-8", "Chybí text zprávy.");
    return;
  }

  String message = server.arg("message");
  message.replace("\r", " ");
  message.replace("\n", " ");
  message.trim();

  while (message.indexOf("  ") >= 0) {
    message.replace("  ", " ");
  }

  if (message.length() == 0) {
    server.send(400, "text/plain; charset=utf-8", "Zpráva nesmí být prázdná.");
    return;
  }

  if (message.length() > CUSTOM_MESSAGE_MAX_LENGTH) {
    message = message.substring(0, CUSTOM_MESSAGE_MAX_LENGTH);
  }

  customMessage = message;
  customMessageActive = true;
  if (cloudMutex != nullptr) xSemaphoreTake(cloudMutex, portMAX_DELAY);
  lastCloudMessageId = "";
  if (cloudMutex != nullptr) xSemaphoreGive(cloudMutex);

  preferences.putString("message", customMessage);
  preferences.putBool("msgActive", true);
  preferences.remove("cloudMsgId");

  alertActive = false;
  autoPageRotation = true;
  lastPageSwitchMs = millis();
  lastEvent = "Zobrazena vlastni zprava";
  showCustomMessageOnLcd();

  Serial.printf("[ZPRAVA] Nova zprava: %s\n", customMessage.c_str());
  buzzerPatternMessage();

  server.sendHeader("Location", "/", true);
  server.send(303, "text/plain; charset=utf-8", "Zpráva byla zobrazena.");
}

void handleClearMessage() {
  String clearedCloudId;
  if (cloudMutex != nullptr) xSemaphoreTake(cloudMutex, portMAX_DELAY);
  clearedCloudId = lastCloudMessageId;
  lastCloudMessageId = "";
  if (cloudMutex != nullptr) xSemaphoreGive(cloudMutex);
  customMessage = "";
  customMessageActive = false;

  preferences.remove("message");
  preferences.putBool("msgActive", false);
  preferences.remove("cloudMsgId");
  if (clearedCloudId.length() > 0 && cloudMutex != nullptr) {
    xSemaphoreTake(cloudMutex, portMAX_DELAY);
    pendingCloudClearAckId = clearedCloudId;
    xSemaphoreGive(cloudMutex);
  }

  lastEvent = "Vlastni zprava smazana";
  lastPageSwitchMs = millis();
  renderLcdPage();

  Serial.println(F("[ZPRAVA] Zprava byla smazana."));
  buzzerPatternMessageCleared();
  server.send(200, "application/json; charset=utf-8",
              "{\"ok\":true,\"message\":\"Zpráva byla smazána z displeje.\"}");
}

void handleApiStatus() {
  const time_t now = time(nullptr);
  const ShiftState shift = calculateShift(now);

  String json = "{";
  json += "\"ok\":true,";
  json += "\"timeValid\":" + String(timeValid ? "true" : "false") + ",";
  json += "\"shift\":\"" + shiftName(shift.id) + "\",";
  json += "\"now\":\"" + formatDateTime(now) + "\",";
  json += "\"end\":\"" + formatDateTime(shift.end) + "\",";
  json += "\"remaining\":\"" + formatRemaining(shift.end, now) + "\",";
  json += "\"wifi\":\"" + htmlEscape(WiFi.status() == WL_CONNECTED ? WiFi.SSID() : String(AP_SSID)) + "\",";
  json += "\"ip\":\"" + (apMode ? WiFi.softAPIP().toString() : WiFi.localIP().toString()) + "\",";
  json += "\"temperature\":\"" + (weather.valid ? oneDecimal(weather.temperature) : String("--")) + "\",";
  json += "\"weather\":\"" + htmlEscape(weather.valid ? weatherDescriptionWeb(weather.weatherCode) : String("Nejsou data")) + "\",";
  json += "\"nameday\":\"" + jsonEscape(namedayValid ? todayNameday : String("Nejsou data")) + "\",";
  updatePowerStatus();
  json += "\"batteryPercent\":" + String(batteryPercent) + ",";
  json += "\"batteryVoltage\":\"" + String(batteryVoltage, 2) + "\",";
  json += "\"powerSource\":\"" + powerSourceText() + "\",";
  json += "\"messageActive\":" + String(customMessageActive ? "true" : "false") + ",";
  json += "\"message\":\"" + jsonEscape(customMessage) + "\"";
  json += "}";
  server.send(200, "application/json; charset=utf-8", json);
}

void handleApiAction() {
  const String action = server.arg("name");

  if (action == "info") {
    currentPage = 0;
    alertActive = false;
    lastPageSwitchMs = millis();
    renderLcdPage();
  } else if (action == "next") {
    currentPage = (currentPage + 1) % PAGE_COUNT;
    alertActive = false;
    lastPageSwitchMs = millis();
    renderLcdPage();
  } else if (action == "light") {
    setBacklight(!backlightOn);
  } else if (action == "buzzer") {
    buzzerTest();
    lastEvent = "Spusten test bzucaku";
  } else if (action == "wifi") {
    server.send(200, "application/json; charset=utf-8",
                "{\"ok\":true,\"message\":\"Probíhá nové připojení Wi-Fi.\"}");
    delay(100);
    connectWiFi();
    configureClock();
    return;
  } else if (action == "restart") {
    server.send(200, "application/json; charset=utf-8",
                "{\"ok\":true,\"message\":\"Zařízení se restartuje.\"}");
    delay(500);
    ESP.restart();
    return;
  } else {
    server.send(400, "application/json; charset=utf-8",
                "{\"ok\":false,\"message\":\"Neznámá akce.\"}");
    return;
  }

  server.send(200, "application/json; charset=utf-8",
              "{\"ok\":true,\"message\":\"Hotovo.\"}");
}

void handleUpdatePage() {
  String html = pageHeader("Aktualizace firmware");
  html.reserve(3500);
  html += F("<section class='card'><h2>OTA aktualizace</h2>");
  html += F("<p class='muted'>Vyber zkompilovaný firmware s příponou .bin. Aktualizaci lze provést z telefonu i počítače přes místní Wi-Fi.</p>");
  html += F("<form method='POST' action='/update' enctype='multipart/form-data'>");
  html += F("<input type='file' name='firmware' accept='.bin' required><br><br>");
  html += F("<button class='primary' type='submit'>Nahrát firmware</button></form>");
  html += F("<p class='muted'>Během aktualizace neodpojuj napájení ani nezavírej stránku. Po úspěšném nahrání se panel automaticky restartuje.</p></section>");
  html += pageFooter();
  server.send(200, "text/html; charset=utf-8", html);
}

void handleUpdateUpload() {
  HTTPUpload& upload = server.upload();

  if (upload.status == UPLOAD_FILE_START) {
    Serial.printf("[OTA] Start: %s\n", upload.filename.c_str());
    lastEvent = "Zahájena OTA aktualizace";
    if (!Update.begin(UPDATE_SIZE_UNKNOWN)) {
      Update.printError(Serial);
    }
  } else if (upload.status == UPLOAD_FILE_WRITE) {
    if (Update.write(upload.buf, upload.currentSize) != upload.currentSize) {
      Update.printError(Serial);
    }
  } else if (upload.status == UPLOAD_FILE_END) {
    if (Update.end(true)) {
      Serial.printf("[OK] OTA dokonceno, %u B\n", upload.totalSize);
      lastEvent = "OTA aktualizace dokončena";
    } else {
      Update.printError(Serial);
      lastEvent = "Chyba OTA aktualizace";
    }
  }
}

void setupWebServer() {
  server.on("/", HTTP_GET, handleRoot);
  server.on("/stats", HTTP_GET, handleStats);
  server.on("/settings", HTTP_GET, handleSettings);
  server.on("/api/status", HTTP_GET, handleApiStatus);
  server.on("/api/action", HTTP_POST, handleApiAction);
  server.on("/api/message", HTTP_POST, handleSetMessage);
  server.on("/api/message/clear", HTTP_POST, handleClearMessage);
  server.on("/update", HTTP_GET, handleUpdatePage);
  server.on(
    "/update", HTTP_POST,
    []() {
      const bool ok = !Update.hasError();
      server.sendHeader("Connection", "close");
      server.send(200, "text/html; charset=utf-8",
        ok
          ? "<html><body><h2>Aktualizace dokončena. Zařízení se restartuje.</h2></body></html>"
          : "<html><body><h2>Aktualizace selhala.</h2></body></html>"
      );
      if (ok) {
        delay(600);
        ESP.restart();
      }
    },
    handleUpdateUpload
  );

  server.onNotFound([]() {
    server.send(404, "text/plain; charset=utf-8", "Stránka nebyla nalezena.");
  });

  server.begin();
  Serial.println(F("[OK] Webovy server spusten."));
  Serial.println(F("[OK] OTA je pripravene na /update."));
}

// ============================================================
//                  STARTOVACI TEST LED
// ============================================================

void startupLedTest() {
  Serial.println(F("[LED TEST] Startovni test diod..."));

  if (lcdReady) {
    lcdLine(0, "SMENOVY PANEL");
    lcdLine(1, "Startovni test LED");
    lcdLine(2, "A -> B -> C -> vse");
    lcdLine(3, "");
  }

  // Nejprve vše vypnout.
  digitalWrite(PIN_LED_A, LOW);
  digitalWrite(PIN_LED_B, LOW);
  digitalWrite(PIN_LED_C, LOW);
  delay(250);

  // LED A.
  if (lcdReady) lcdLine(3, "Test LED A");
  digitalWrite(PIN_LED_A, HIGH);
  delay(600);
  digitalWrite(PIN_LED_A, LOW);
  delay(200);

  // LED B.
  if (lcdReady) lcdLine(3, "Test LED B");
  digitalWrite(PIN_LED_B, HIGH);
  delay(600);
  digitalWrite(PIN_LED_B, LOW);
  delay(200);

  // LED C.
  if (lcdReady) lcdLine(3, "Test LED C");
  digitalWrite(PIN_LED_C, HIGH);
  delay(600);
  digitalWrite(PIN_LED_C, LOW);
  delay(200);

  // Všechny LED současně.
  if (lcdReady) lcdLine(3, "Vsechny LED");
  digitalWrite(PIN_LED_A, HIGH);
  digitalWrite(PIN_LED_B, HIGH);
  digitalWrite(PIN_LED_C, HIGH);
  delay(1000);

  // Po testu vše vypnout. Správná LED směny se rozsvítí
  // později po synchronizaci času a vykreslení hlavní stránky.
  digitalWrite(PIN_LED_A, LOW);
  digitalWrite(PIN_LED_B, LOW);
  digitalWrite(PIN_LED_C, LOW);

  if (lcdReady) {
    lcdLine(2, "Test dokoncen");
    lcdLine(3, "Spoustim system...");
  }

  Serial.println(F("[LED TEST] Startovni test dokoncen."));
  delay(500);
}

// ============================================================
//                         SETUP / LOOP
// ============================================================

void setup() {
  Serial.begin(115200);
  delay(1500);

  printBootInfo();
  Serial.println(F("[START] Inicializace systemu..."));

  setenv("TZ", TZ_CZECH, 1);
  tzset();
  Serial.println(F("[OK] Casove pasmo CR nastaveno."));

  preferences.begin("shiftpanel", false);
  backlightOn = preferences.getBool("backlight", true);
  customMessage = preferences.getString("message", "");
  customMessageActive = preferences.getBool("msgActive", false) &&
                        customMessage.length() > 0;
  lastCloudMessageId = preferences.getString("cloudMsgId", "");
  buzzerEnabled = preferences.getBool("buzzer", true);
  Serial.printf("[OK] Podsviceni LCD: %s\n", backlightOn ? "zapnuto" : "vypnuto");
  Serial.printf("[OK] Vlastni zprava: %s\n",
                customMessageActive ? "aktivni" : "neni aktivni");
  Serial.printf("[OK] Bzucak: %s (GPIO%d)\n",
                buzzerEnabled ? "zapnuty" : "vypnuty", PIN_BUZZER);

  pinMode(PIN_BATTERY_ADC_CTRL, OUTPUT);
  digitalWrite(PIN_BATTERY_ADC_CTRL, LOW);
  pinMode(PIN_BATTERY_ADC, INPUT);
  pinMode(PIN_USB_SENSE, INPUT);
  analogSetPinAttenuation(PIN_BATTERY_ADC, ADC_2_5db);
  analogSetPinAttenuation(PIN_USB_SENSE, ADC_11db);
  updatePowerStatus(true);
  Serial.printf("[OK] Napajeni: %.2f V / %u %% / %s\n",
                batteryVoltage, batteryPercent, powerSourceText().c_str());

  pinMode(PIN_BUZZER, OUTPUT);
  buzzerSet(false);
  pinMode(PIN_LED_A, OUTPUT);
  pinMode(PIN_LED_B, OUTPUT);
  pinMode(PIN_LED_C, OUTPUT);
  pinMode(PIN_BUTTON_1, INPUT_PULLUP);
  pinMode(PIN_BUTTON_2, INPUT_PULLUP);
  pinMode(PIN_BUTTON_3, INPUT_PULLUP);
  digitalWrite(PIN_LED_A, LOW);
  digitalWrite(PIN_LED_B, LOW);
  digitalWrite(PIN_LED_C, LOW);
  Serial.println(F("[OK] LED vystupy inicializovany."));
  Serial.printf("[OK] Tlacitka: GPIO%d, GPIO%d, GPIO%d (INPUT_PULLUP)\n",
                PIN_BUTTON_1, PIN_BUTTON_2, PIN_BUTTON_3);

  Serial.printf("[I2C] SDA GPIO%d, SCL GPIO%d, 100 kHz\n",
                PIN_I2C_SDA, PIN_I2C_SCL);
  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
  Wire.setClock(100000);
  initializeLcd();

  startupLedTest();
  buzzerPatternStartup();

  if (lcdReady) {
    lcdLine(0, "SMENOVY PANEL");
    lcdLine(1, "Heltec LoRa 32 V4");
    lcdLine(2, "Pripojuji WiFi...");
    lcdLine(3, "");
  }

  connectWiFi();
  configureClock();
  setupWebServer();

  cloudMutex = xSemaphoreCreateMutex();
  if (cloudMutex != nullptr) {
    xTaskCreatePinnedToCore(
      cloudWorkerTask, "railway-cloud", 12288, nullptr, 1,
      &cloudTaskHandle, 0);
    Serial.println(cloudConfigured()
      ? F("[OK] Railway cloudova komunikace spustena.")
      : F("[CLOUD] Dopln CLOUD_BASE_URL a DEVICE_API_KEY."));
  } else {
    Serial.println(F("[CLOUD] Nelze vytvorit synchronizacni mutex."));
  }

  if (lcdReady) {
    lcdLine(2, WiFi.status() == WL_CONNECTED ? "WiFi pripojeno" : "Nouzovy AP aktivni");
    lcdLine(3, apMode ? WiFi.softAPIP().toString() : WiFi.localIP().toString());
  }

  Serial.println(F("[NTP] Cekam maximalne 7 sekund na cas..."));
  uint32_t start = millis();
  while (!isTimeValid() && millis() - start < 7000UL) {
    server.handleClient();
    delay(100);
  }

  timeValid = isTimeValid();
  if (timeValid) {
    Serial.printf("[OK] Cas synchronizovan: %s\n", formatDateTime(time(nullptr)).c_str());
  } else {
    Serial.println(F("[VAROVANI] Cas zatim neni synchronizovan."));
  }

  maintainOnlineData();

  if (timeValid) {
    lastShiftForBuzzer = static_cast<int>(calculateShift(time(nullptr)).id);
  }

  lastPageSwitchMs = millis();
  renderLcdPage();

  serialDivider();
  Serial.println(F("[OK] SYSTEM JE PRIPRAVEN"));
  if (WiFi.status() == WL_CONNECTED) {
    Serial.printf("[WEB] http://%s/\n", WiFi.localIP().toString().c_str());
    Serial.printf("[OTA] http://%s/update\n", WiFi.localIP().toString().c_str());
  } else if (apMode) {
    Serial.printf("[WEB] http://%s/\n", WiFi.softAPIP().toString().c_str());
    Serial.printf("[OTA] http://%s/update\n", WiFi.softAPIP().toString().c_str());
  }
  serialDivider();

  printSerialStatus();
}

void loop() {
  server.handleClient();
  processCloudResults();
  updateButtons();
  maintainConnectivity();
  maintainOnlineData();
  updatePowerStatus();

  if (alertActive && static_cast<int32_t>(millis() - alertUntilMs) >= 0) {
    alertActive = false;
    renderLcdPage();
  }

  if (ledTestActive &&
      static_cast<int32_t>(millis() - ledTestUntilMs) >= 0) {
    ledTestActive = false;

    if (timeValid) {
      const ShiftState shift = calculateShift(time(nullptr));
      updateShiftLeds(shift);
    } else {
      digitalWrite(PIN_LED_A, LOW);
      digitalWrite(PIN_LED_B, LOW);
      digitalWrite(PIN_LED_C, LOW);
    }

    Serial.println(F("[LED TEST] Test ukoncen."));
  }

  checkScheduledAlerts();

  // Zvukové upozornění při skutečné změně směny.
  if (timeValid) {
    const int currentShiftId = static_cast<int>(calculateShift(time(nullptr)).id);

    if (lastShiftForBuzzer < 0) {
      lastShiftForBuzzer = currentShiftId;
    } else if (currentShiftId != lastShiftForBuzzer) {
      lastShiftForBuzzer = currentShiftId;
      buzzerPatternShiftChange();
      lastEvent = "Zmena smeny - zvukove upozorneni";
      renderLcdPage();
    }
  }

  // Automatické přepínání obrazovek každých 10 sekund.
  // Během plánovaného hlášení zůstane hlášení na displeji.
  if (autoPageRotation &&
      !alertActive &&
      !customMessageActive &&
      millis() - lastPageSwitchMs >= PAGE_SWITCH_INTERVAL_MS) {
    lastPageSwitchMs = millis();
    currentPage = (currentPage + 1) % PAGE_COUNT;
    renderLcdPage();
  }

  if (millis() - lastLcdRefreshMs >= 1000UL) {
    lastLcdRefreshMs = millis();
    renderLcdPage();
  }

  if (millis() - lastSerialStatusMs >= 10000UL) {
    lastSerialStatusMs = millis();
    printSerialStatus();
  }

  delay(2);
}

// Railway používá veřejný HTTPS certifikát. ESP32 zde záměrně používá
// setInsecure(), protože kořenový certifikát Railway se může při změně domény
// nebo poskytovatele obnovit. Přenos je šifrovaný, ale certifikát není ověřen;
// bezpečnost požadavků proto stojí také na tajném X-Device-Key. Pro přísné
// ověření nahraď tuto funkci voláním client.setCACert() s aktuálním CA řetězcem.
void configureCloudTls(WiFiClientSecure& client) {
  client.setInsecure();
  client.setTimeout(CLOUD_HTTP_TIMEOUT_MS / 1000);
}

bool cloudConfigured() {
  return String(CLOUD_BASE_URL).startsWith("https://") &&
         String(CLOUD_BASE_URL).indexOf("DOPLNIT") < 0 &&
         String(DEVICE_API_KEY) != "DOPLNIT" &&
         strlen(DEVICE_API_KEY) >= 8;
}

String cloudUrl(const char* path) {
  String base = CLOUD_BASE_URL;
  while (base.endsWith("/")) base.remove(base.length() - 1);
  return base + path;
}

int cloudRequest(const char* method, const String& url,
                 const String& body, String& response) {
  WiFiClientSecure client;
  configureCloudTls(client);
  HTTPClient http;
  http.setConnectTimeout(CLOUD_HTTP_TIMEOUT_MS);
  http.setTimeout(CLOUD_HTTP_TIMEOUT_MS);
  if (!http.begin(client, url)) return -1;

  http.addHeader("X-Device-Key", DEVICE_API_KEY);
  if (body.length() > 0) http.addHeader("Content-Type", "application/json");

  int code = -1;
  if (strcmp(method, "GET") == 0) {
    code = http.GET();
  } else {
    code = http.POST(body);
  }
  if (code > 0) response = http.getString();
  http.end();
  return code;
}

void queueCloudMessage(const String& id, const String& text) {
  if (cloudMutex == nullptr) return;
  xSemaphoreTake(cloudMutex, portMAX_DELAY);
  pendingCloudMessageId = id;
  pendingCloudMessageText = text;
  pendingCloudMessage = true;
  xSemaphoreGive(cloudMutex);
}

void queueCloudClear(const String& id) {
  if (cloudMutex == nullptr) return;
  xSemaphoreTake(cloudMutex, portMAX_DELAY);
  pendingCloudClearId = id;
  pendingCloudClear = true;
  xSemaphoreGive(cloudMutex);
}

void pollCloudMessage() {
  String response;
  const String url = cloudUrl("/api/device/message?deviceId=") + DEVICE_ID;
  const int code = cloudRequest("GET", url, "", response);
  if (code != HTTP_CODE_OK) {
    if (code > 0) Serial.printf("[CLOUD] Zprava: HTTP %d\n", code);
    return;
  }

  DynamicJsonDocument doc(1024);
  if (deserializeJson(doc, response) != DeserializationError::Ok) {
    Serial.println(F("[CLOUD] Zprava: neplatny JSON."));
    return;
  }

  const bool hasMessage = doc["hasMessage"] | false;
  if (!hasMessage) {
    String currentId;
    xSemaphoreTake(cloudMutex, portMAX_DELAY);
    currentId = lastCloudMessageId;
    xSemaphoreGive(cloudMutex);
    if (currentId.length() > 0) queueCloudClear(currentId);
    return;
  }

  const String id = doc["message"]["id"].as<String>();
  String text = doc["message"]["text"].as<String>();
  text.replace("\r", " ");
  text.replace("\n", " ");
  text.trim();
  if (id.length() == 0 || text.length() == 0) return;
  if (text.length() > CUSTOM_MESSAGE_MAX_LENGTH) {
    text = text.substring(0, CUSTOM_MESSAGE_MAX_LENGTH);
  }

  String currentId;
  xSemaphoreTake(cloudMutex, portMAX_DELAY);
  currentId = lastCloudMessageId;
  xSemaphoreGive(cloudMutex);
  if (id != currentId) queueCloudMessage(id, text);
}

bool sendCloudConfirmation(const char* path, const String& messageId) {
  if (messageId.length() == 0) return true;
  DynamicJsonDocument doc(384);
  doc["deviceId"] = DEVICE_ID;
  doc["messageId"] = messageId;
  String body;
  serializeJson(doc, body);
  String response;
  const int code = cloudRequest("POST", cloudUrl(path), body, response);
  if (code < 200 || code >= 300) {
    Serial.printf("[CLOUD] Potvrzeni %s: HTTP %d\n", path, code);
    return false;
  }
  return true;
}

String cloudShiftRemaining(time_t endTime, time_t now) {
  long total = endTime > now
    ? static_cast<long>(difftime(endTime, now))
    : 0;
  const long hours = total / 3600L;
  const int minutes = (total % 3600L) / 60L;
  const int seconds = total % 60L;
  char value[16];
  snprintf(value, sizeof(value), "%02ld:%02d:%02d", hours, minutes, seconds);
  return String(value);
}

void sendCloudStatus() {
  const time_t now = time(nullptr);
  const ShiftState shift = calculateShift(now);
  DynamicJsonDocument doc(1536);
  doc["deviceId"] = DEVICE_ID;
  doc["firmwareVersion"] = FIRMWARE_VERSION;
  doc["shift"] = shiftName(shift.id);
  doc["shiftRemaining"] = cloudShiftRemaining(shift.end, now);
  doc["batteryVoltage"] = serialized(String(batteryVoltage, 2));
  doc["batteryPercent"] = batteryPercent;
  doc["powerSource"] = powerSourceText();
  doc["wifiRssi"] = WiFi.RSSI();
  doc["localIp"] = WiFi.localIP().toString();
  doc["weather"] = weather.valid
    ? weatherDescriptionWeb(weather.weatherCode) + ", " +
      String(weather.temperature, 1) + " C"
    : "Nejsou data";
  doc["nameday"] = namedayValid ? todayNameday : "Nejsou data";

  xSemaphoreTake(cloudMutex, portMAX_DELAY);
  doc["displayedMessageId"] = lastCloudMessageId;
  doc["displayedMessage"] = customMessageActive ? customMessage : "";
  xSemaphoreGive(cloudMutex);

  String body;
  serializeJson(doc, body);
  String response;
  const int code = cloudRequest(
    "POST", cloudUrl("/api/device/status"), body, response);
  if (code < 200 || code >= 300) {
    Serial.printf("[CLOUD] Stav: HTTP %d\n", code);
  }
}

void cloudWorkerTask(void* parameter) {
  uint32_t lastMessagePoll = 0;
  uint32_t lastStatusPost = 0;
  for (;;) {
    if (cloudConfigured() && WiFi.status() == WL_CONNECTED) {
      const uint32_t nowMs = millis();
      if (lastMessagePoll == 0 ||
          nowMs - lastMessagePoll >= CLOUD_MESSAGE_INTERVAL_MS) {
        lastMessagePoll = nowMs;
        pollCloudMessage();
      }
      if (lastStatusPost == 0 ||
          nowMs - lastStatusPost >= CLOUD_STATUS_INTERVAL_MS) {
        lastStatusPost = nowMs;
        sendCloudStatus();
      }

      String ackId;
      String clearAckId;
      xSemaphoreTake(cloudMutex, portMAX_DELAY);
      ackId = pendingCloudAckId;
      clearAckId = pendingCloudClearAckId;
      xSemaphoreGive(cloudMutex);
      if (sendCloudConfirmation("/api/device/message/ack", ackId) &&
          ackId.length() > 0) {
        xSemaphoreTake(cloudMutex, portMAX_DELAY);
        if (pendingCloudAckId == ackId) pendingCloudAckId = "";
        xSemaphoreGive(cloudMutex);
      }
      if (sendCloudConfirmation(
            "/api/device/message/clear-ack", clearAckId) &&
          clearAckId.length() > 0) {
        xSemaphoreTake(cloudMutex, portMAX_DELAY);
        if (pendingCloudClearAckId == clearAckId) {
          pendingCloudClearAckId = "";
        }
        xSemaphoreGive(cloudMutex);
      }
    }
    vTaskDelay(pdMS_TO_TICKS(100));
  }
}

void processCloudResults() {
  if (cloudMutex == nullptr) return;
  String newId;
  String newText;
  String clearId;
  bool applyMessage = false;
  bool applyClear = false;

  xSemaphoreTake(cloudMutex, portMAX_DELAY);
  if (pendingCloudMessage) {
    newId = pendingCloudMessageId;
    newText = pendingCloudMessageText;
    pendingCloudMessage = false;
    applyMessage = true;
  }
  if (pendingCloudClear) {
    clearId = pendingCloudClearId;
    pendingCloudClear = false;
    applyClear = true;
  }
  xSemaphoreGive(cloudMutex);

  if (applyMessage) {
    customMessage = newText;
    customMessageActive = true;
    xSemaphoreTake(cloudMutex, portMAX_DELAY);
    lastCloudMessageId = newId;
    xSemaphoreGive(cloudMutex);
    preferences.putString("message", customMessage);
    preferences.putBool("msgActive", true);
    preferences.putString("cloudMsgId", lastCloudMessageId);
    alertActive = false;
    autoPageRotation = true;
    lastPageSwitchMs = millis();
    lastEvent = "Prijata zprava z Railway";
    showCustomMessageOnLcd();
    buzzerPatternMessage();
    xSemaphoreTake(cloudMutex, portMAX_DELAY);
    pendingCloudAckId = newId;
    xSemaphoreGive(cloudMutex);
    Serial.printf("[CLOUD] Nova zprava ID %s zobrazena.\n", newId.c_str());
  }

  if (applyClear && clearId == lastCloudMessageId) {
    customMessage = "";
    customMessageActive = false;
    xSemaphoreTake(cloudMutex, portMAX_DELAY);
    lastCloudMessageId = "";
    xSemaphoreGive(cloudMutex);
    preferences.remove("message");
    preferences.putBool("msgActive", false);
    preferences.remove("cloudMsgId");
    lastEvent = "Railway zprava smazana";
    lastPageSwitchMs = millis();
    renderLcdPage();
    buzzerPatternMessageCleared();
    xSemaphoreTake(cloudMutex, portMAX_DELAY);
    pendingCloudClearAckId = clearId;
    xSemaphoreGive(cloudMutex);
    Serial.printf("[CLOUD] Zprava ID %s smazana.\n", clearId.c_str());
  }
}
