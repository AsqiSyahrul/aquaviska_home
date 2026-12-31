#define TINY_GSM_MODEM_SIM800
#define TINY_GSM_RX_BUFFER 1024

#include <Wire.h>
#include <OneWire.h>
#include <DallasTemperature.h>
#include <LiquidCrystal_I2C.h>
#include <RTClib.h>
#include <TinyGsmClient.h>
#include <PubSubClient.h>
#include <ArduinoJson.h>
#include <Preferences.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Update.h>
#include <esp_task_wdt.h>
#include <math.h>
#include <string.h>
#include <strings.h>

#include "secrets.h"

// ============================================================================
// IDENTITAS PERANGKAT & VERSI FIRMWARE
// ============================================================================
// AQUAVISKA Home: 4 sensor (Suhu, pH, Turbidity, TDS), tanpa GPS, DO, & MicroSD.
// Ubah FW_VERSION (mis. "1.0.2-ota") saat export .bin untuk bukti uji OTA.
#define DEVICE_CODE "AQU-001"
#define FW_VERSION  "1.0.2-fix ntp"

const char TOPIC_DATA[]   = "aquaviska/device/" DEVICE_CODE "/data";
const char TOPIC_CONFIG[] = "aquaviska/device/" DEVICE_CODE "/config";
const char TOPIC_STATUS[] = "aquaviska/device/" DEVICE_CODE "/status";

// Koordinat statis lokasi perangkat (ubah sesuai lokasi instalasi)
const double FIXED_LAT = -7.5584716;
const double FIXED_LNG = 110.7744570;

// ============================================================================
// DEFINISI PIN HARDWARE (SESUAI PCB AQUAVISKA HOME - TANPA MICROSD)
// ============================================================================
#define ONE_WIRE_BUS    4
#define PH_PIN          34   // ADC1 (aman saat Wi-Fi aktif)
#define TURB_PIN        35   // ADC1
#define TDS_PIN         36   // ADC1 (VP)
#define RELAY_PIN       27
#define I2C_SDA         21
#define I2C_SCL         22
#define SIM_RX          26
#define SIM_TX          25
#define OTA_TRIGGER_PIN 0    // Tombol BOOT bawaan ESP32 (tahan 3 detik)
// Pin SPI MicroSD (GPIO 5, 18, 19, 23) tidak lagi digunakan.

// ============================================================================
// PARAMETER OPERASIONAL, BUFFER RAM, KEAMANAN, & WATCHDOG
// ============================================================================
const unsigned long SAMPLE_OFF_MS         = 9000UL;     // 9s relay TDS mati
const unsigned long SAMPLE_ON_MS          = 1000UL;     // 1s stabilisasi TDS & konversi DS18B20
const unsigned long LCD_INTERVAL_MS       = 3000UL;
const unsigned long GPRS_RETRY_MS         = 10000UL;
const unsigned long MQTT_RETRY_MS         = 5000UL;
const unsigned long TIME_RETRY_MS         = 15000UL;
const unsigned long TIME_RESYNC_MS        = 21600000UL; // Resync NTP tiap 6 jam
const uint8_t       GPRS_MAX_FAIL_RESTART = 6;
const uint32_t      WDT_TIMEOUT_SEC       = 90;
const unsigned long MIN_VALID_UNIX        = 1704067200UL; // 2024-01-01 00:00:00 UTC
const unsigned long MAX_VALID_UNIX        = 4102444800UL; // 2100-01-01 00:00:00 UTC

// Buffer offline sementara di SRAM ESP32 (pengganti MicroSD)
// 60 slot x 10 detik = cadangan ~10 menit saat koneksi GPRS/MQTT putus sementara.
// Catatan: data di RAM hilang apabila ESP32 restart/kehilangan daya.
const size_t  RAM_QUEUE_SIZE  = 60;
const uint8_t RAM_FLUSH_BATCH = 5;

const unsigned long OTA_HOLD_MS           = 3000UL;     // Tahan tombol BOOT 3 detik
const unsigned long OTA_TIMEOUT_MS        = 300000UL;   // Timeout otomatis 5 menit
const uint8_t       OTA_MAX_AUTH_FAIL     = 5;          // Lockout setelah 5x salah password
const unsigned long OTA_LOCKOUT_MS        = 60000UL;    // Durasi lockout 60 detik
const unsigned int  MAX_CONFIG_BYTES      = 768;

// ============================================================================
// STRUKTUR REKAMAN SENSOR (RING BUFFER RAM)
// ============================================================================
struct SensorRecord {
  unsigned long timestamp;
  float temp;
  float ph;
  float turb;
  float tds;
  float rawPhV;
  float rawTurbV;
  float rawTdsV;
  int16_t rssi;
  uint8_t statusCode;  // 0:AMAN, 1:WASPADA, 2:BAHAYA, 3:ERR_SNS
  uint8_t flags;       // bit0:tempOk, bit1:phOk, bit2:turbOk, bit3:tdsOk
};

// ============================================================================
// PARAMETER KALIBRASI SENSOR (DISIMPAN PERSISTEN DI NVS)
// ============================================================================
const float R1 = 10.0f;
const float R2 = 20.0f;
const float DIVIDER_MULT = (R1 + R2) / R2; // 1.5x

float voltagePH4     = 2.80f;  // Default buffer pH 4.01 (sesuaikan hasil ukur probe fisik)
float voltagePH7     = 1.50f;  // Default buffer pH 7.00
float turbVoltClear  = 4.20f;  // Tegangan air jernih (0 NTU)
float turbVoltDirty  = 0.50f;  // Tegangan air sangat keruh (3000 NTU)
float turbVoltOffset = 0.00f;  // Offset tambahan opsional
float kValueTDS      = 1.00f;
float tempOffset     = 0.00f;

// ============================================================================
// OBJEK PERANGKAT & STATE GLOBAL
// ============================================================================
OneWire oneWire(ONE_WIRE_BUS);
DallasTemperature ds18b20(&oneWire);
LiquidCrystal_I2C lcd(0x27, 20, 4);
RTC_DS1307 rtc;
Preferences prefs;
WebServer server(80);

HardwareSerial SerialSIM(2);
TinyGsm modem(SerialSIM);
TinyGsmClient gsmClient(modem);
PubSubClient mqtt(gsmClient);

unsigned long lastGprsReconnectAttempt = 0;
unsigned long lastMqttReconnectAttempt = 0;
unsigned long lastTimeSyncAttempt      = 0;
unsigned long lastTimeSyncSuccess      = 0;
uint8_t       gprsFailCount            = 0;

unsigned long relayTimer   = 0;
bool          isTdsOn      = false;
unsigned long lcdTimer     = 0;
int           lcdSlide     = -1;

unsigned long otaBtnPressedAt = 0;
bool          pendingOtaMode  = false;
bool          isOtaMode       = false;

// Nilai pembacaan & diagnosa sensor
float valTemp        = 25.0f;
float valPh          = 7.0f;
float valTurb        = 0.0f;
float valTds         = 0.0f;
float rawPhVoltage   = 0.0f;
float rawTurbVoltage = 0.0f;
float rawTdsVoltage  = 0.0f;
int   modemCsq       = 99;

bool  isFirstTempCycle = true;
bool  hasValidTemp     = false;
bool  tempSensorOk     = false;
bool  phSensorOk       = false;
bool  turbSensorOk     = false;
bool  tdsSensorOk      = false;

unsigned long unixTime       = 0;
unsigned long baseUnixTime   = 0;
unsigned long baseSyncMillis = 0;
bool isRtcAvailable          = false;
bool isTimeValid             = false;
bool isNetTimeSynced         = false;

// State RAM Ring Buffer
SensorRecord ramQueue[RAM_QUEUE_SIZE];
size_t   ramQueueHead    = 0;
size_t   ramQueueTail    = 0;
size_t   ramQueueCount   = 0;
uint32_t ramDroppedCount = 0;

uint32_t secRejectedCount = 0;
char     clientIdBuf[48];

// State mode Web OTA
unsigned long otaLastActivityMs   = 0;
unsigned long otaLockoutUntilMs   = 0;
uint8_t       otaAuthFailCount    = 0;
bool          otaUploadAuthorized = false;
bool          otaUploadStarted    = false;
bool          otaUploadSuccess    = false;
size_t        otaWrittenBytes     = 0;
char          otaUploadError[96]  = {0};
bool          otaExitRequested    = false;
bool          otaRebootScheduled  = false;
unsigned long otaRebootAtMs       = 0;

// Karakter kustom progress bar LCD
byte barFilled[8] = {
  0b11111, 0b11111, 0b11111, 0b11111,
  0b11111, 0b11111, 0b11111, 0b11111
};
byte barEmpty[8] = {
  0b11111, 0b00000, 0b00000, 0b00000,
  0b00000, 0b00000, 0b00000, 0b11111
};

// ============================================================================
// HALAMAN WEB OTA (100% OFFLINE TANPA CDN EKSTERNAL)
// ============================================================================
const char OTA_PAGE_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="id">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>AQUAVISKA Web OTA</title>
<style>
  body{font-family:system-ui,-apple-system,sans-serif;background:#0f172a;color:#e2e8f0;margin:0;padding:20px}
  .card{max-width:440px;margin:20px auto;background:#1e293b;border-radius:12px;padding:24px;box-shadow:0 10px 25px rgba(0,0,0,.4)}
  h1{font-size:20px;margin:0 0 6px;color:#38bdf8}
  .sub{font-size:13px;color:#94a3b8;margin:0 0 18px}
  table{width:100%;border-collapse:collapse;font-size:13px;margin-bottom:18px}
  td{padding:6px 0;border-bottom:1px solid #334155}
  td:last-child{text-align:right;font-weight:600;color:#f8fafc}
  input[type=file]{width:100%;box-sizing:border-box;padding:10px;border:1px dashed #64748b;border-radius:8px;background:#0f172a;color:#e2e8f0;margin-bottom:14px}
  .btn{width:100%;padding:12px;border:0;border-radius:8px;font-weight:600;font-size:14px;cursor:pointer;margin-top:8px}
  .btn-primary{background:#0284c7;color:#fff}
  .btn-primary:disabled{background:#475569;cursor:not-allowed}
  .btn-exit{background:#334155;color:#e2e8f0}
  .prog-wrap{width:100%;height:14px;background:#0f172a;border-radius:7px;overflow:hidden;margin:14px 0 8px}
  .prog-bar{height:100%;width:0%;background:#22c55e;transition:width .15s}
  #msg{font-size:13px;min-height:18px;text-align:center;color:#cbd5e1}
</style>
</head>
<body>
<div class="card">
  <h1>AQUAVISKA Maintenance OTA</h1>
  <p class="sub">Mode Pembaruan Firmware Lokal Terautentikasi</p>
  <table>
    <tr><td>Device Code</td><td>%DEVICE%</td></tr>
    <tr><td>Versi Aktif</td><td>v%FW%</td></tr>
    <tr><td>Waktu Build</td><td>%BUILD%</td></tr>
    <tr><td>Free Heap</td><td>%HEAP% B</td></tr>
    <tr><td>Antrean Buffer RAM</td><td>%RAMQ%</td></tr>
    <tr><td>Status Sensor</td><td>%STATUS%</td></tr>
    <tr><td>Pembacaan Terakhir</td><td>pH %PH% | %TDS% ppm | %TURB% NTU | %TEMP% C</td></tr>
    <tr><td>Event Keamanan Ditolak</td><td>%SEC_REJ%</td></tr>
  </table>
  <form id="otaForm">
    <input type="file" id="fwFile" name="firmware" accept=".bin" required>
    <button type="submit" id="btnUp" class="btn btn-primary">Upload &amp; Update Firmware (.bin)</button>
  </form>
  <div class="prog-wrap"><div class="prog-bar" id="bar"></div></div>
  <div id="msg">Siap menerima file firmware .bin ESP32.</div>
  <button type="button" class="btn btn-exit" onclick="exitOta()">Keluar &amp; Restart ke Mode Normal</button>
</div>
<script>
const form = document.getElementById('otaForm');
const bar  = document.getElementById('bar');
const msg  = document.getElementById('msg');
const btn  = document.getElementById('btnUp');
form.addEventListener('submit', function(e){
  e.preventDefault();
  const f = document.getElementById('fwFile').files[0];
  if(!f){ msg.textContent='Pilih file .bin terlebih dahulu.'; return; }
  if(!f.name.toLowerCase().endsWith('.bin')){ msg.textContent='Error: file wajib berekstensi .bin'; return; }
  const fd = new FormData();
  fd.append('firmware', f, f.name);
  const xhr = new XMLHttpRequest();
  xhr.open('POST', '/update', true);
  btn.disabled = true;
  msg.textContent = 'Mengunggah firmware...';
  xhr.upload.onprogress = function(ev){
    if(ev.lengthComputable){
      const pct = Math.round((ev.loaded / ev.total) * 100);
      bar.style.width = pct + '%';
      msg.textContent = 'Progress: ' + pct + '%';
    }
  };
  xhr.onload = function(){
    let txt = 'Selesai';
    try { txt = JSON.parse(xhr.responseText).msg || txt; } catch(_){}
    msg.textContent = txt;
    if(xhr.status !== 200){ btn.disabled = false; bar.style.background='#ef4444'; }
    else { bar.style.width='100%'; bar.style.background='#22c55e'; }
  };
  xhr.onerror = function(){ msg.textContent='Koneksi terputus saat upload.'; btn.disabled=false; };
  xhr.send(fd);
});
function exitOta(){
  if(!confirm('Keluar dari mode OTA dan restart ke mode SIM800L?')) return;
  fetch('/exit', {method:'POST', credentials:'same-origin'}).then(()=>{ msg.textContent='Merestart perangkat...'; });
}
</script>
</body>
</html>
)rawliteral";

// ============================================================================
// DEKLARASI FORWARD
// ============================================================================
void publishStatusEvent(const char* stateStr, const char* eventName, const char* detail);
uint8_t evaluateWaterStatusCode();
const char* statusCodeToStr(uint8_t code);
const char* evaluateWaterStatus();
const char* shortWaterStatus();
void enterOtaMode();

// ============================================================================
// UTILITAS WATCHDOG & KEAMANAN
// ============================================================================
void initWatchdog() {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  esp_task_wdt_config_t wdtCfg = {
    .timeout_ms = WDT_TIMEOUT_SEC * 1000,
    .idle_core_mask = 0,
    .trigger_panic = true
  };
  if (esp_task_wdt_reconfigure(&wdtCfg) != ESP_OK) {
    esp_task_wdt_init(&wdtCfg);
  }
  if (esp_task_wdt_status(NULL) != ESP_OK) {
    esp_task_wdt_add(NULL);
  }
#else
  esp_task_wdt_init(WDT_TIMEOUT_SEC, true);
  esp_task_wdt_add(NULL);
#endif
}

void buildUniqueClientId() {
  uint64_t mac = ESP.getEfuseMac();
  snprintf(clientIdBuf, sizeof(clientIdBuf), "AQUAVISKA-%s-%04X%04X",
           DEVICE_CODE,
           (uint16_t)(mac >> 16),
           (uint16_t)(mac & 0xFFFF));
}

// ============================================================================
// PERSISTENSI KALIBRASI (NVS / PREFERENCES)
// ============================================================================
void loadCalibrationFromNVS() {
  if (!prefs.begin("aqv-cal", true)) {
    Serial.println("[NVS] Gagal membuka namespace baca, gunakan nilai default.");
    return;
  }
  float vPh4   = prefs.getFloat("ph4",    voltagePH4);
  float vPh7   = prefs.getFloat("ph7",    voltagePH7);
  float tClr   = prefs.getFloat("tClr",   turbVoltClear);
  float tDrt   = prefs.getFloat("tDrt",   turbVoltDirty);
  float tOff   = prefs.getFloat("tOff",   turbVoltOffset);
  float kTds   = prefs.getFloat("kTds",   kValueTDS);
  float tmpOff = prefs.getFloat("tmpOff", tempOffset);
  prefs.end();

  if (isfinite(vPh4) && isfinite(vPh7) && fabsf(vPh7 - vPh4) >= 0.2f &&
      vPh4 >= 0.5f && vPh4 <= 5.0f && vPh7 >= 0.5f && vPh7 <= 5.0f) {
    voltagePH4 = vPh4;
    voltagePH7 = vPh7;
  }
  if (isfinite(tClr) && isfinite(tDrt) && fabsf(tClr - tDrt) >= 0.2f &&
      tClr >= 0.5f && tClr <= 5.0f && tDrt >= 0.0f && tDrt <= 4.5f) {
    turbVoltClear = tClr;
    turbVoltDirty = tDrt;
  }
  if (isfinite(tOff) && tOff >= -2.0f && tOff <= 2.0f) turbVoltOffset = tOff;
  if (isfinite(kTds) && kTds >= 0.1f && kTds <= 5.0f)  kValueTDS      = kTds;
  if (isfinite(tmpOff) && tmpOff >= -10.0f && tmpOff <= 10.0f) tempOffset = tmpOff;

  Serial.printf("[NVS] Kalibrasi dimuat | pH4:%.2f pH7:%.2f tClr:%.2f tDrt:%.2f tOff:%.2f kTDS:%.2f tmpOff:%.2f\n",
                voltagePH4, voltagePH7, turbVoltClear, turbVoltDirty, turbVoltOffset, kValueTDS, tempOffset);
}

bool saveCalibrationToNVS() {
  if (!prefs.begin("aqv-cal", false)) {
    Serial.println("[NVS] Gagal membuka namespace tulis.");
    return false;
  }
  prefs.putFloat("ph4",    voltagePH4);
  prefs.putFloat("ph7",    voltagePH7);
  prefs.putFloat("tClr",   turbVoltClear);
  prefs.putFloat("tDrt",   turbVoltDirty);
  prefs.putFloat("tOff",   turbVoltOffset);
  prefs.putFloat("kTds",   kValueTDS);
  prefs.putFloat("tmpOff", tempOffset);
  prefs.end();
  Serial.println("[NVS] Kalibrasi disimpan permanen.");
  return true;
}

// ============================================================================
// STARTUP ANIMATION & BOOT PROGRESS UI (SEMUA BARIS <= 20 CHAR)
// ============================================================================
void playStartupSplash() {
  lcd.createChar(0, barFilled);
  lcd.createChar(1, barEmpty);
  lcd.clear();

  lcd.setCursor(0, 0);
  lcd.print("====================");
  lcd.setCursor(0, 3);
  lcd.print("====================");

  const char brand[] = "AQUAVISKA";
  for (int i = 0; i < 9; i++) {
    lcd.setCursor(5 + i, 1);
    lcd.write(byte(0));
    delay(60);
    lcd.setCursor(5 + i, 1);
    lcd.print(brand[i]);
    delay(70);
  }

  delay(150);
  const char subtitle[] = "Home v" FW_VERSION;
  int subCol = (20 - (int)strlen(subtitle)) / 2;
  if (subCol < 0) subCol = 0;
  lcd.setCursor(subCol, 2);
  lcd.print(subtitle);

  delay(650);
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("===  AQUAVISKA  ====");
}

void updateBootScreen(const char* statusText, const char* hwSummary, int percent) {
  percent = constrain(percent, 0, 100);

  char line1[21];
  snprintf(line1, sizeof(line1), "%-20.20s", statusText);
  lcd.setCursor(0, 1);
  lcd.print(line1);

  char line2[21];
  snprintf(line2, sizeof(line2), "%-20.20s", hwSummary);
  lcd.setCursor(0, 2);
  lcd.print(line2);

  int filledBlocks = (percent * 15) / 100;
  lcd.setCursor(0, 3);
  for (int i = 0; i < 15; i++) {
    lcd.write(i < filledBlocks ? byte(0) : byte(1));
  }
  char pctText[6];
  snprintf(pctText, sizeof(pctText), " %3d%%", percent);
  lcd.print(pctText);
}

// ============================================================================
// UTILITAS WAKTU (DS1307 OPSIONAL + NTP + HTTP UTC + NITZ/CLTS FALLBACK)
// ============================================================================
bool applyUtcUnixTime(unsigned long utcUnix, const char* sourceTag) {
  if (utcUnix < MIN_VALID_UNIX || utcUnix >= MAX_VALID_UNIX) {
    return false;
  }
  if (isRtcAvailable) {
    rtc.adjust(DateTime((uint32_t)utcUnix));
  }
  baseUnixTime = utcUnix;
  baseSyncMillis = millis();
  isTimeValid = true;
  isNetTimeSynced = true;
  lastTimeSyncSuccess = millis();

  DateTime utcDt((uint32_t)utcUnix);
  DateTime wibDt((uint32_t)(utcUnix + 25200UL)); // WIB = UTC+7
  Serial.printf("[%s] UTC: %04d-%02d-%02d %02d:%02d:%02d | WIB: %04d-%02d-%02d %02d:%02d:%02d | Unix: %lu\n",
                sourceTag,
                utcDt.year(), utcDt.month(), utcDt.day(),
                utcDt.hour(), utcDt.minute(), utcDt.second(),
                wibDt.year(), wibDt.month(), wibDt.day(),
                wibDt.hour(), wibDt.minute(), wibDt.second(),
                utcUnix);
  return true;
}

bool readModemClockAsUtc(const char* sourceTag, bool applyTzOffset) {
  int year = 0, month = 0, day = 0, hour = 0, minute = 0, second = 0;
  float timezone = 0.0f;
  if (!modem.getNetworkTime(&year, &month, &day, &hour, &minute, &second, &timezone)) {
    return false;
  }
  if (year < 2024 || year >= 2100) {
    return false;
  }

  DateTime clockDt(year, month, day, hour, minute, second);
  long tzOffsetSec = 0;
  // Hanya kurangi offset timezone untuk NITZ/CLTS (jam lokal operator),
  // JANGAN untuk NTP karena AT+CNTP sudah dipanggil dengan offset 0 (UTC).
  if (applyTzOffset && isfinite(timezone) && timezone >= -12.0f && timezone <= 14.0f) {
    tzOffsetSec = lroundf(timezone * 3600.0f);
  }
  int64_t correctedUtc = (int64_t)clockDt.unixtime() - (int64_t)tzOffsetSec;
  if (correctedUtc < (int64_t)MIN_VALID_UNIX || correctedUtc >= (int64_t)MAX_VALID_UNIX) {
    return false;
  }

  Serial.printf("[%s] Jam modem: %04d-%02d-%02d %02d:%02d:%02d (TZ:%+.2f jam, koreksiTZ:%s)\n",
                sourceTag, year, month, day, hour, minute, second, timezone,
                applyTzOffset ? "YA" : "TIDAK");
  return applyUtcUnixTime((unsigned long)correctedUtc, sourceTag);
}

bool syncTimeViaHttp() {
  Serial.println("[HTTP-TIME] Sinkronisasi waktu via HTTP Date header (UTC)...");
  TinyGsmClient httpClient(modem);
  if (!httpClient.connect("google.com", 80)) {
    Serial.println("[HTTP-TIME] Gagal terhubung ke server HTTP.");
    return false;
  }

  httpClient.print("HEAD / HTTP/1.1\r\nHost: google.com\r\nConnection: close\r\n\r\n");
  unsigned long timeout = millis();
  while (httpClient.connected() && millis() - timeout < 10000UL) {
    if (httpClient.available()) {
      char lineBuf[128];
      size_t n = httpClient.readBytesUntil('\n', lineBuf, sizeof(lineBuf) - 1);
      lineBuf[n] = '\0';
      while (n > 0 && (lineBuf[n - 1] == '\r' || lineBuf[n - 1] == ' ')) {
        lineBuf[--n] = '\0';
      }

      if (strncasecmp(lineBuf, "Date:", 5) == 0) {
        const char* comma = strchr(lineBuf, ',');
        if (comma && strlen(comma) >= 24) {
          const char* p = comma + 2;
          int day = 0, year = 0, hour = 0, minute = 0, second = 0;
          char monthStr[4] = {0};
          if (sscanf(p, "%2d %3s %4d %2d:%2d:%2d", &day, monthStr, &year, &hour, &minute, &second) == 6) {
            int month = 0;
            const char* months[] = {"Jan", "Feb", "Mar", "Apr", "May", "Jun", "Jul", "Aug", "Sep", "Oct", "Nov", "Dec"};
            for (int i = 0; i < 12; i++) {
              if (strcasecmp(monthStr, months[i]) == 0) {
                month = i + 1;
                break;
              }
            }
            if (year >= 2024 && year < 2100 && month >= 1 && day >= 1) {
              DateTime netTime(year, month, day, hour, minute, second);
              httpClient.stop();
              return applyUtcUnixTime(netTime.unixtime(), "HTTP-TIME");
            }
          }
        }
      }
      if (n == 0) break;
    }
  }
  httpClient.stop();
  return false;
}

bool syncTimeFromNetwork() {
  if (!modem.isGprsConnected()) return false;

  // 1. Prioritas utama: NTP server 162.159.200.1 (UTC+0)
  Serial.println("[NTP] Menyinkronkan waktu ke NTP 162.159.200.1 (UTC+0)...");
  int8_t ntpResult = modem.NTPServerSync("162.159.200.1", 0);
  Serial.printf("[NTP] Kode hasil AT+CNTP: %d (1 = sukses)\n", ntpResult);

  if (ntpResult == 1 && readModemClockAsUtc("NTP", false)) {
    return true;
  }

  // 2. Fallback kedua: HTTP Date header (selalu GMT/UTC murni)
  Serial.println("[NTP] NTP UDP gagal/tidak didukung operator, beralih ke HTTP Date...");
  if (syncTimeViaHttp()) {
    return true;
  }

  // 3. Fallback terakhir: NITZ / +CLTS=1 operator (jam lokal -> kurangi offset TZ)
  Serial.println("[NTP] HTTP gagal, mencoba jam jaringan seluler (NITZ/CLTS)...");
  return readModemClockAsUtc("NITZ-CLTS", true);
}

unsigned long getCurrentUnixTime() {
  if (isRtcAvailable) {
    DateTime now = rtc.now();
    if (now.year() >= 2024 && now.year() < 2100) {
      return now.unixtime();
    }
  }
  if (baseUnixTime > 0) {
    return baseUnixTime + ((millis() - baseSyncMillis) / 1000UL);
  }
  return 0;
}

// ============================================================================
// UTILITAS ADC ESP32 (analogReadMilliVolts + TRIMMED MEAN)
// ============================================================================
float getRawVoltage(int pin) {
  const int SAMPLES = 15;
  const int TRIM = 3; // buang 3 sampel terendah & 3 tertinggi
  uint32_t buf[SAMPLES];

  for (int i = 0; i < SAMPLES; i++) {
    buf[i] = analogReadMilliVolts(pin);
    delay(2);
  }
  for (int i = 1; i < SAMPLES; i++) {
    uint32_t key = buf[i];
    int j = i - 1;
    while (j >= 0 && buf[j] > key) {
      buf[j + 1] = buf[j];
      j--;
    }
    buf[j + 1] = key;
  }
  uint32_t sum = 0;
  for (int i = TRIM; i < SAMPLES - TRIM; i++) {
    sum += buf[i];
  }
  return (sum / (float)(SAMPLES - 2 * TRIM)) / 1000.0f;
}

float getDividedVoltage(int pin) {
  return getRawVoltage(pin) * DIVIDER_MULT;
}

float mapFloat(float value, float inMin, float inMax, float outMin, float outMax) {
  if (fabsf(inMax - inMin) < 0.0001f) return outMin;
  return (value - inMin) * (outMax - outMin) / (inMax - inMin) + outMin;
}

// ============================================================================
// EVALUASI STATUS KUALITAS AIR (CONTOH BAKU MUTU BUDIDAYA AIR TAWAR)
// ============================================================================
uint8_t evaluateWaterStatusCode() {
  if (!tempSensorOk || !phSensorOk || !turbSensorOk || !tdsSensorOk) {
    return 3; // ERR_SNS
  }
  bool critical = (valPh < 6.0f || valPh > 9.0f) ||
                  (valTemp < 22.0f || valTemp > 32.0f) ||
                  (valTds > 1000.0f) ||
                  (valTurb > 200.0f);
  if (critical) return 2; // BAHAYA

  bool warning = (valPh < 6.5f || valPh > 8.5f) ||
                 (valTemp < 25.0f || valTemp > 30.0f) ||
                 (valTds > 500.0f) ||
                 (valTurb > 50.0f);
  if (warning) return 1; // WASPADA

  return 0; // AMAN
}

const char* statusCodeToStr(uint8_t code) {
  switch (code) {
    case 1:  return "WASPADA";
    case 2:  return "BAHAYA";
    case 3:  return "ERR_SNS";
    default: return "AMAN";
  }
}

const char* evaluateWaterStatus() {
  return statusCodeToStr(evaluateWaterStatusCode());
}

const char* shortWaterStatus() {
  switch (evaluateWaterStatusCode()) {
    case 1:  return "WASP";
    case 2:  return "BHY!";
    case 3:  return "ERR!";
    default: return "AMAN";
  }
}

// ============================================================================
// PEMBACAAN SENSOR (DIPANGGIL TEPAT 1 DETIK SETELAH REQUEST DS18B20 & RELAY ON)
// ============================================================================
void readAllSensors() {
  // 1. Suhu DS18B20 (konversi 750ms sudah selesai karena dimulai 1s sebelumnya)
  float temperature = ds18b20.getTempCByIndex(0);
  bool tempValidNow = (temperature != DEVICE_DISCONNECTED_C &&
                       temperature > -55.0f &&
                       temperature < 125.0f &&
                       !(isFirstTempCycle && temperature == 85.0f));
  if (tempValidNow) {
    valTemp = temperature + tempOffset;
    tempSensorOk = true;
    hasValidTemp = true;
  } else {
    tempSensorOk = false;
  }
  isFirstTempCycle = false;

  // 2. pH (Rumus linear: '+' bukan '-')
  rawPhVoltage = getDividedVoltage(PH_PIN);
  phSensorOk = (rawPhVoltage > 0.02f && rawPhVoltage < 4.98f);
  if (fabsf(voltagePH7 - voltagePH4) >= 0.2f) {
    const float slope = (7.00f - 4.01f) / (voltagePH7 - voltagePH4);
    valPh = 7.00f + slope * (rawPhVoltage - voltagePH7);
    valPh = constrain(valPh, 0.0f, 14.0f);
  }

  // 3. Turbidity (kalibrasi 2 titik dinamis + offset)
  rawTurbVoltage = getDividedVoltage(TURB_PIN) - turbVoltOffset;
  turbSensorOk = (rawTurbVoltage >= -0.2f && rawTurbVoltage < 4.98f);
  float lowV  = (turbVoltDirty < turbVoltClear) ? turbVoltDirty : turbVoltClear;
  float highV = (turbVoltDirty < turbVoltClear) ? turbVoltClear : turbVoltDirty;
  float boundedTurb = constrain(rawTurbVoltage, lowV, highV);
  valTurb = constrain(mapFloat(boundedTurb, turbVoltClear, turbVoltDirty, 0.0f, 3000.0f), 0.0f, 3000.0f);

  // 4. TDS dengan kompensasi suhu (gunakan 25.0C bila DS18B20 error)
  rawTdsVoltage = getRawVoltage(TDS_PIN);

  // Matikan relay TDS segera setelah pembacaan ADC selesai (sebelum perintah AT SIM800L)
  digitalWrite(RELAY_PIN, LOW);

  tdsSensorOk = (rawTdsVoltage >= 0.0f && rawTdsVoltage < 3.28f);
  float compTemp = hasValidTemp ? valTemp : 25.0f;
  float denom = 1.0f + 0.02f * (compTemp - 25.0f);
  if (denom < 0.2f) denom = 0.2f;
  const float compV = rawTdsVoltage / denom;
  valTds = (133.42f * powf(compV, 3) - 255.86f * compV * compV + 857.39f * compV) * 0.5f * kValueTDS;
  if (!isfinite(valTds) || valTds < 0.0f) valTds = 0.0f;

  unixTime = getCurrentUnixTime();
  if (modem.isNetworkConnected()) {
    modemCsq = modem.getSignalQuality();
  } else {
    modemCsq = 99;
  }

  Serial.printf("[SENSOR] T:%.2fC(%s) | pH:%.2f(%.2fV) | Turb:%.1f(%.2fV) | TDS:%.0f(%.3fV) | %s | CSQ:%d | Q:%u | TS:%lu\n",
                valTemp, tempSensorOk ? "OK" : "ERR",
                valPh, rawPhVoltage,
                valTurb, rawTurbVoltage,
                valTds, rawTdsVoltage,
                evaluateWaterStatus(),
                modemCsq,
                (unsigned)ramQueueCount,
                unixTime);
}

// ============================================================================
// SERIALISASI PAYLOAD & BUFFER OFFLINE RAM (PENGGANTI MICROSD)
// ============================================================================
size_t buildSensorJson(const SensorRecord& rec, char* outBuf, size_t outSize) {
  StaticJsonDocument<768> doc;
  doc["deviceCode"]  = DEVICE_CODE;
  doc["fw_version"]  = FW_VERSION;
  doc["timestamp"]   = rec.timestamp;
  doc["temperature"] = rec.temp;
  doc["ph"]          = rec.ph;
  doc["turbidity"]   = rec.turb;
  doc["tds"]         = rec.tds;
  doc["status"]      = statusCodeToStr(rec.statusCode);
  doc["rssi"]        = rec.rssi;
  doc["latitude"]    = FIXED_LAT;
  doc["longitude"]   = FIXED_LNG;

  JsonObject rawV = doc.createNestedObject("raw_voltage");
  rawV["pH"]        = rec.rawPhV;
  rawV["turbidity"] = rec.rawTurbV;
  rawV["tds"]       = rec.rawTdsV;

  JsonObject sOk = doc.createNestedObject("sensor_ok");
  sOk["temp"] = (rec.flags & 0x01) != 0;
  sOk["ph"]   = (rec.flags & 0x02) != 0;
  sOk["turb"] = (rec.flags & 0x04) != 0;
  sOk["tds"]  = (rec.flags & 0x08) != 0;

  return serializeJson(doc, outBuf, outSize);
}

void pushRamQueue(const SensorRecord& rec) {
  // Jangan buang slot RAM untuk data tanpa timestamp valid (akan ditolak Zod di worker)
  if (rec.timestamp < MIN_VALID_UNIX) {
    Serial.println("[RAM-BUF] Waktu belum tersinkron, data dilewati dari antrean.");
    return;
  }

  if (ramQueueCount >= RAM_QUEUE_SIZE) {
    // Jika penuh, timpa data paling lama (ring buffer FIFO)
    ramQueueHead = (ramQueueHead + 1) % RAM_QUEUE_SIZE;
    ramQueueCount--;
    ramDroppedCount++;
  }

  ramQueue[ramQueueTail] = rec;
  ramQueueTail = (ramQueueTail + 1) % RAM_QUEUE_SIZE;
  ramQueueCount++;

  Serial.printf("[RAM-BUF] Disimpan sementara (%u/%u, drop:%lu)\n",
                (unsigned)ramQueueCount,
                (unsigned)RAM_QUEUE_SIZE,
                (unsigned long)ramDroppedCount);
}

void flushRamQueue() {
  if (ramQueueCount == 0 || !mqtt.connected()) return;

  char payload[512];
  uint8_t sentCount = 0;

  while (ramQueueCount > 0 && sentCount < RAM_FLUSH_BATCH && mqtt.connected()) {
    size_t n = buildSensorJson(ramQueue[ramQueueHead], payload, sizeof(payload));
    if (n == 0) {
      // Lewati slot korup bila terjadi
      ramQueueHead = (ramQueueHead + 1) % RAM_QUEUE_SIZE;
      ramQueueCount--;
      continue;
    }

    if (mqtt.publish(TOPIC_DATA, payload)) {
      ramQueueHead = (ramQueueHead + 1) % RAM_QUEUE_SIZE;
      ramQueueCount--;
      sentCount++;
      mqtt.loop();
      esp_task_wdt_reset();
      delay(50);
    } else {
      break; // Pertahankan data di head agar dikirim ulang siklus berikutnya
    }
  }

  if (sentCount > 0) {
    Serial.printf("[RAM-BUF] Terkirim %u data antrean (sisa: %u/%u)\n",
                  sentCount,
                  (unsigned)ramQueueCount,
                  (unsigned)RAM_QUEUE_SIZE);
  }
}

// ============================================================================
// STATUS EVENT & CALLBACK MQTT TERVALIDASI
// ============================================================================
void publishStatusEvent(const char* stateStr, const char* eventName, const char* detail) {
  if (!mqtt.connected()) return;

  StaticJsonDocument<512> doc;
  doc["deviceCode"]   = DEVICE_CODE;
  doc["state"]        = stateStr;
  doc["fw_version"]   = FW_VERSION;
  doc["event"]        = eventName;
  doc["detail"]       = detail;
  doc["rssi"]         = modemCsq;
  doc["sec_rejected"] = secRejectedCount;
  doc["uptime_s"]     = millis() / 1000UL;
  doc["timestamp"]    = getCurrentUnixTime();

  char payload[384];
  size_t n = serializeJson(doc, payload, sizeof(payload));
  if (n > 0) {
    bool retained = (strcmp(eventName, "boot") == 0 || strcmp(eventName, "online") == 0);
    mqtt.publish(TOPIC_STATUS, (const uint8_t*)payload, n, retained);
  }
}

void mqttCallback(char* topic, byte* payload, unsigned int length) {
  if (strcmp(topic, TOPIC_CONFIG) != 0) return;

  if (length == 0 || length > MAX_CONFIG_BYTES) {
    secRejectedCount++;
    Serial.printf("[SEC] Payload config ditolak (ukuran: %u byte).\n", length);
    publishStatusEvent("online", "config_rejected", "invalid_payload_size");
    return;
  }

  StaticJsonDocument<768> doc;
  DeserializationError err = deserializeJson(doc, payload, length);
  if (err) {
    secRejectedCount++;
    Serial.printf("[SEC] JSON config rusak: %s\n", err.c_str());
    publishStatusEvent("online", "config_rejected", "invalid_json");
    return;
  }

  if (doc.containsKey("deviceCode")) {
    const char* targetCode = doc["deviceCode"] | "";
    if (strcmp(targetCode, DEVICE_CODE) != 0) {
      secRejectedCount++;
      Serial.printf("[SEC] deviceCode tidak cocok: %s\n", targetCode);
      publishStatusEvent("online", "config_rejected", "device_code_mismatch");
      return;
    }
  }

  const char* configType = doc["type"] | "";

  // 1. Perintah masuk mode Maintenance Web OTA
  if (strcmp(configType, "ota_mode") == 0) {
    bool enableOta = doc["enable"] | false;
    if (enableOta) {
      Serial.println("[OTA] Perintah masuk mode maintenance OTA diterima.");
      publishStatusEvent("maintenance_ota", "ota_mode", "entering_softap_ota");
      pendingOtaMode = true;
    }
    return;
  }

  // 2. Perintah kalibrasi sensor
  if (strcmp(configType, "calibration") != 0) {
    secRejectedCount++;
    Serial.printf("[SEC] Tipe config tidak dikenal ditolak: %s\n", configType);
    publishStatusEvent("online", "config_rejected", "unknown_config_type");
    return;
  }

  JsonObject data = doc["data"].as<JsonObject>();
  if (data.isNull()) {
    secRejectedCount++;
    publishStatusEvent("online", "config_rejected", "missing_data_object");
    return;
  }

  float newV4   = voltagePH4;
  float newV7   = voltagePH7;
  float newClr  = turbVoltClear;
  float newDrt  = turbVoltDirty;
  float newOff  = turbVoltOffset;
  float newKTds = kValueTDS;
  float newTmp  = tempOffset;
  uint8_t updatedFields = 0;

  if (data["voltagePH4"].is<float>())          { newV4 = data["voltagePH4"].as<float>();      updatedFields++; }
  else if (data["PH4_VOLTAGE"].is<float>())    { newV4 = data["PH4_VOLTAGE"].as<float>();     updatedFields++; }

  if (data["voltagePH7"].is<float>())          { newV7 = data["voltagePH7"].as<float>();      updatedFields++; }
  else if (data["voltagePH6"].is<float>())     { newV7 = data["voltagePH6"].as<float>();      updatedFields++; }
  else if (data["PH7_VOLTAGE"].is<float>())    { newV7 = data["PH7_VOLTAGE"].as<float>();     updatedFields++; }

  if (data["turbVoltClear"].is<float>())       { newClr = data["turbVoltClear"].as<float>();  updatedFields++; }
  else if (data["TURB_V_CLEAR"].is<float>())   { newClr = data["TURB_V_CLEAR"].as<float>();   updatedFields++; }

  if (data["turbVoltDirty"].is<float>())       { newDrt = data["turbVoltDirty"].as<float>();  updatedFields++; }
  else if (data["TURB_V_DIRTY"].is<float>())   { newDrt = data["TURB_V_DIRTY"].as<float>();   updatedFields++; }

  if (data["turbVoltOffset"].is<float>())      { newOff = data["turbVoltOffset"].as<float>(); updatedFields++; }

  if (data["kValueTDS"].is<float>())           { newKTds = data["kValueTDS"].as<float>();     updatedFields++; }
  else if (data["TDS_FACTOR"].is<float>())     { newKTds = data["TDS_FACTOR"].as<float>();    updatedFields++; }

  if (data["tempOffset"].is<float>())          { newTmp = data["tempOffset"].as<float>();     updatedFields++; }

  if (updatedFields == 0) {
    secRejectedCount++;
    publishStatusEvent("online", "calibration_rejected", "no_valid_fields");
    return;
  }

  bool valid = isfinite(newV4) && isfinite(newV7) &&
               newV4 >= 0.5f && newV4 <= 5.0f &&
               newV7 >= 0.5f && newV7 <= 5.0f &&
               fabsf(newV7 - newV4) >= 0.2f &&
               isfinite(newClr) && isfinite(newDrt) &&
               newClr >= 0.5f && newClr <= 5.0f &&
               newDrt >= 0.0f && newDrt <= 4.5f &&
               fabsf(newClr - newDrt) >= 0.2f &&
               isfinite(newOff) && newOff >= -2.0f && newOff <= 2.0f &&
               isfinite(newKTds) && newKTds >= 0.1f && newKTds <= 5.0f &&
               isfinite(newTmp) && newTmp >= -10.0f && newTmp <= 10.0f;

  if (!valid) {
    secRejectedCount++;
    Serial.println("[SEC] Kalibrasi ditolak: nilai di luar rentang aman.");
    publishStatusEvent("online", "calibration_rejected", "out_of_safe_range");
    return;
  }

  voltagePH4     = newV4;
  voltagePH7     = newV7;
  turbVoltClear  = newClr;
  turbVoltDirty  = newDrt;
  turbVoltOffset = newOff;
  kValueTDS      = newKTds;
  tempOffset     = newTmp;

  bool saved = saveCalibrationToNVS();
  publishStatusEvent("online", "calibration_accepted", saved ? "saved_nvs" : "ram_only");
}

bool reconnectMQTT() {
  Serial.print("[MQTT] Mencoba koneksi...");

  const char lwtPayload[] = "{\"deviceCode\":\"" DEVICE_CODE "\",\"state\":\"offline\",\"fw_version\":\"" FW_VERSION "\"}";

  if (mqtt.connect(clientIdBuf, MQTT_USER, MQTT_PASSWORD, TOPIC_STATUS, 1, true, lwtPayload)) {
    Serial.println(" Terhubung!");
    if (!mqtt.subscribe(TOPIC_CONFIG)) {
      Serial.println("[MQTT] Gagal subscribe topic config, memutus koneksi.");
      mqtt.disconnect();
      return false;
    }
    Serial.println("[MQTT] Subscribe config berhasil.");
    publishStatusEvent("online", "online", "mqtt_connected");
    return true;
  }

  Serial.printf(" Gagal, rc=%d\n", mqtt.state());
  return false;
}

void processAndSendData() {
  uint8_t flags = 0;
  if (tempSensorOk) flags |= 0x01;
  if (phSensorOk)   flags |= 0x02;
  if (turbSensorOk) flags |= 0x04;
  if (tdsSensorOk)  flags |= 0x08;

  SensorRecord rec = {
    .timestamp  = unixTime,
    .temp       = valTemp,
    .ph         = valPh,
    .turb       = valTurb,
    .tds        = valTds,
    .rawPhV     = rawPhVoltage,
    .rawTurbV   = rawTurbVoltage,
    .rawTdsV    = rawTdsVoltage,
    .rssi       = (int16_t)modemCsq,
    .statusCode = evaluateWaterStatusCode(),
    .flags      = flags
  };

  char payload[512];
  size_t n = buildSensorJson(rec, payload, sizeof(payload));
  if (n == 0) {
    Serial.println("[JSON] Gagal serialisasi payload.");
    return;
  }

  if (mqtt.connected()) {
    if (mqtt.publish(TOPIC_DATA, payload)) {
      Serial.printf("[MQTT] Terkirim: %s\n", payload);
      flushRamQueue();
    } else {
      Serial.println("[MQTT] Gagal kirim. Menyimpan ke buffer RAM...");
      pushRamQueue(rec);
    }
  } else {
    Serial.println("[KONEKSI] MQTT terputus. Menyimpan ke buffer RAM...");
    pushRamQueue(rec);
  }
}

// ============================================================================
// MODE MAINTENANCE WEB OTA (WIFI SOFTAP + HTTP BASIC AUTH SISI SERVER)
// ============================================================================
bool checkOtaAuth() {
  unsigned long now = millis();
  if (otaLockoutUntilMs > 0) {
    if ((long)(now - otaLockoutUntilMs) < 0) {
      server.send(429, "text/plain", "Terlalu banyak percobaan gagal. Dikunci sementara 60 detik.");
      return false;
    }
    otaLockoutUntilMs = 0;
    otaAuthFailCount = 0;
  }

  if (!server.authenticate(OTA_USER, OTA_PASS)) {
    otaAuthFailCount++;
    secRejectedCount++;
    Serial.printf("[SEC][OTA] Autentikasi gagal (%u/%u)\n", otaAuthFailCount, OTA_MAX_AUTH_FAIL);
    if (otaAuthFailCount >= OTA_MAX_AUTH_FAIL) {
      otaLockoutUntilMs = now + OTA_LOCKOUT_MS;
      Serial.println("[SEC][OTA] Lockout 60 detik aktif.");
      server.send(429, "text/plain", "Akses dikunci sementara (60 detik).");
      return false;
    }
    server.requestAuthentication(BASIC_AUTH, "AQUAVISKA-OTA", "Login diperlukan untuk OTA");
    return false;
  }

  otaAuthFailCount = 0;
  otaLastActivityMs = now;
  return true;
}

void handleOtaRoot() {
  if (!checkOtaAuth()) return;

  String html = FPSTR(OTA_PAGE_HTML);
  html.replace("%DEVICE%",  DEVICE_CODE);
  html.replace("%FW%",      FW_VERSION);
  html.replace("%BUILD%",   __DATE__ " " __TIME__);
  html.replace("%HEAP%",    String(ESP.getFreeHeap()));
  html.replace("%RAMQ%",    String(ramQueueCount) + " / " + String(RAM_QUEUE_SIZE));
  html.replace("%STATUS%",  evaluateWaterStatus());
  html.replace("%PH%",      String(valPh, 2));
  html.replace("%TDS%",     String(valTds, 0));
  html.replace("%TURB%",    String(valTurb, 0));
  html.replace("%TEMP%",    String(valTemp, 1));
  html.replace("%SEC_REJ%", String(secRejectedCount));

  server.send(200, "text/html", html);
}

void handleOtaUpload() {
  HTTPUpload& upload = server.upload();

  if (upload.status == UPLOAD_FILE_START) {
    otaUploadAuthorized = false;
    otaUploadStarted    = false;
    otaUploadSuccess    = false;
    otaWrittenBytes     = 0;
    otaUploadError[0]   = '\0';

    if (otaLockoutUntilMs > 0 && (long)(millis() - otaLockoutUntilMs) < 0) {
      strlcpy(otaUploadError, "Akses sedang dikunci sementara.", sizeof(otaUploadError));
      return;
    }
    if (!server.authenticate(OTA_USER, OTA_PASS)) {
      strlcpy(otaUploadError, "Autentikasi ditolak.", sizeof(otaUploadError));
      return;
    }
    otaUploadAuthorized = true;
    otaLastActivityMs = millis();

    size_t nameLen = upload.filename.length();
    if (nameLen < 5 || strcasecmp(upload.filename.c_str() + nameLen - 4, ".bin") != 0) {
      strlcpy(otaUploadError, "File wajib berekstensi .bin", sizeof(otaUploadError));
      secRejectedCount++;
      return;
    }
    Serial.printf("[OTA] Memulai upload: %s\n", upload.filename.c_str());

  } else if (upload.status == UPLOAD_FILE_WRITE) {
    if (!otaUploadAuthorized || otaUploadError[0] != '\0') return;
    otaLastActivityMs = millis();
    esp_task_wdt_reset();

    if (!otaUploadStarted) {
      if (upload.currentSize == 0) return;
      if (upload.buf[0] != 0xE9) {
        strlcpy(otaUploadError, "Header file bukan firmware ESP32 valid (0xE9).", sizeof(otaUploadError));
        secRejectedCount++;
        return;
      }
      if (!Update.begin(UPDATE_SIZE_UNKNOWN)) {
        snprintf(otaUploadError, sizeof(otaUploadError), "Update.begin gagal: %s", Update.errorString());
        return;
      }
      otaUploadStarted = true;
    }

    size_t written = Update.write(upload.buf, upload.currentSize);
    if (written != upload.currentSize) {
      snprintf(otaUploadError, sizeof(otaUploadError), "Gagal tulis flash: %s", Update.errorString());
      Update.abort();
      otaUploadStarted = false;
      return;
    }
    otaWrittenBytes += written;

  } else if (upload.status == UPLOAD_FILE_END) {
    if (!otaUploadAuthorized) return;
    if (otaUploadError[0] == '\0' && otaUploadStarted && otaWrittenBytes > 0) {
      if (Update.end(true)) {
        otaUploadSuccess = true;
        Serial.printf("[OTA] Firmware diterima utuh: %u byte\n", (unsigned)otaWrittenBytes);
      } else {
        snprintf(otaUploadError, sizeof(otaUploadError), "Update.end gagal: %s", Update.errorString());
      }
    } else if (otaUploadError[0] == '\0') {
      strlcpy(otaUploadError, "Tidak ada data firmware diterima.", sizeof(otaUploadError));
    }

  } else if (upload.status == UPLOAD_FILE_ABORTED) {
    if (otaUploadStarted) {
      Update.abort();
      otaUploadStarted = false;
    }
    strlcpy(otaUploadError, "Upload dibatalkan.", sizeof(otaUploadError));
  }
}

void enterOtaMode() {
  isOtaMode = true;
  digitalWrite(RELAY_PIN, LOW);
  isTdsOn = false;

  if (mqtt.connected()) mqtt.disconnect();
  if (modem.isGprsConnected()) modem.gprsDisconnect();

  WiFi.mode(WIFI_AP);
  WiFi.softAP(OTA_AP_SSID, OTA_AP_PASS);
  IPAddress apIP = WiFi.softAPIP();

  server.on("/", HTTP_GET, handleOtaRoot);
  server.on("/update", HTTP_POST,
    []() {
      if (!checkOtaAuth()) return;
      if (otaUploadSuccess) {
        server.send(200, "application/json",
                    "{\"ok\":true,\"msg\":\"Firmware berhasil diperbarui. Perangkat akan restart...\"}");
        otaRebootScheduled = true;
        otaRebootAtMs = millis() + 1500UL;
      } else {
        char resp[192];
        snprintf(resp, sizeof(resp), "{\"ok\":false,\"msg\":\"%s\"}",
                 otaUploadError[0] ? otaUploadError : "Update gagal.");
        server.send(400, "application/json", resp);
      }
    },
    handleOtaUpload
  );
  server.on("/exit", HTTP_POST, []() {
    if (!checkOtaAuth()) return;
    server.send(200, "application/json", "{\"ok\":true,\"msg\":\"Restarting...\"}");
    otaExitRequested = true;
    otaRebootAtMs = millis() + 1000UL;
  });
  server.begin();

  otaLastActivityMs = millis();
  otaExitRequested = false;
  otaRebootScheduled = false;

  Serial.println("==========================================");
  Serial.println("[OTA] MODE MAINTENANCE AKTIF");
  Serial.printf("[OTA] SSID : %s\n", OTA_AP_SSID);
  Serial.printf("[OTA] IP   : %s\n", apIP.toString().c_str());
  Serial.printf("[OTA] FW   : v%s\n", FW_VERSION);
  Serial.println("==========================================");

  unsigned long lastLcdOta = 0;
  while (isOtaMode) {
    server.handleClient();
    esp_task_wdt_reset();

    unsigned long now = millis();
    if ((otaRebootScheduled || otaExitRequested) && (long)(now - otaRebootAtMs) >= 0) {
      Serial.println("[OTA] Restarting ESP32...");
      delay(100);
      ESP.restart();
    }

    unsigned long elapsed = now - otaLastActivityMs;
    if (elapsed >= OTA_TIMEOUT_MS) {
      Serial.println("[OTA] Timeout maintenance tercapai. Kembali ke mode normal...");
      ESP.restart();
    }

    if (now - lastLcdOta >= 1000UL) {
      lastLcdOta = now;
      unsigned long remainSec = (OTA_TIMEOUT_MS - elapsed) / 1000UL;
      char line[21];

      lcd.clear();
      lcd.setCursor(0, 0);
      lcd.print("=== MODE WEB OTA ===");

      snprintf(line, sizeof(line), "%.20s", OTA_AP_SSID);
      lcd.setCursor(0, 1);
      lcd.print(line);

      snprintf(line, sizeof(line), "IP:%-17s", apIP.toString().c_str());
      lcd.setCursor(0, 2);
      lcd.print(line);

      snprintf(line, sizeof(line), "v%-10.10s S:%3lus", FW_VERSION, remainSec);
      lcd.setCursor(0, 3);
      lcd.print(line);
    }
    delay(5);
  }
}

void checkOtaButton() {
  if (digitalRead(OTA_TRIGGER_PIN) == LOW) {
    if (otaBtnPressedAt == 0) {
      otaBtnPressedAt = millis();
    } else if (millis() - otaBtnPressedAt >= OTA_HOLD_MS) {
      otaBtnPressedAt = 0;
      pendingOtaMode = true;
    }
  } else {
    otaBtnPressedAt = 0;
  }
}

// ============================================================================
// TAMPILAN LCD CAROUSEL (SEMUA BARIS TEPAT <= 20 KARAKTER)
// ============================================================================
void updateLCD() {
  if (millis() - lcdTimer < LCD_INTERVAL_MS) return;

  lcdTimer = millis();
  lcdSlide = (lcdSlide + 1) % 3;
  lcd.clear();

  char line[21];
  if (lcdSlide == 0) {
    lcd.setCursor(0, 0);
    lcd.print("--- DATA SENSOR ----");

    snprintf(line, sizeof(line), "pH  : %5.2f  [%s]", valPh, shortWaterStatus());
    lcd.setCursor(0, 1);
    lcd.print(line);

    snprintf(line, sizeof(line), "TDS : %5.0f ppm", valTds);
    lcd.setCursor(0, 2);
    lcd.print(line);

    snprintf(line, sizeof(line), "Turb: %5.0f NTU", valTurb);
    lcd.setCursor(0, 3);
    lcd.print(line);

  } else if (lcdSlide == 1) {
    lcd.setCursor(0, 0);
    lcd.print("-- LOKASI & WAKTU --");

    snprintf(line, sizeof(line), "Lat: %.4f", FIXED_LAT);
    lcd.setCursor(0, 1);
    lcd.print(line);

    snprintf(line, sizeof(line), "Lng: %.4f", FIXED_LNG);
    lcd.setCursor(0, 2);
    lcd.print(line);

    unsigned long currentUnix = getCurrentUnixTime();
    if (isTimeValid && currentUnix > 0) {
      DateTime wibNow((uint32_t)(currentUnix + 25200UL)); // WIB = UTC+7
      snprintf(line, sizeof(line), "TIME:%02d.%02d.%02d(%s)",
               wibNow.hour(), wibNow.minute(), wibNow.second(),
               isNetTimeSynced ? "sync" : "rtc!");
    } else {
      snprintf(line, sizeof(line), "TIME:--.--.--(wait)");
    }
    lcd.setCursor(0, 3);
    lcd.print(line);

  } else {
    lcd.setCursor(0, 0);
    lcd.print("-- STATUS SYSTEM ---");

    snprintf(line, sizeof(line), "T:%4.1fC v%.10s", valTemp, FW_VERSION);
    lcd.setCursor(0, 1);
    lcd.print(line);

    snprintf(line, sizeof(line), "NET:%-2s CSQ:%2d Q:%02u",
             modem.isGprsConnected() ? "OK" : "NO",
             modemCsq,
             (unsigned)ramQueueCount);
    lcd.setCursor(0, 2);
    lcd.print(line);

    snprintf(line, sizeof(line), "MQTT:%-3s | %-7s",
             mqtt.connected() ? "OK" : "OFF",
             evaluateWaterStatus());
    lcd.setCursor(0, 3);
    lcd.print(line);
  }
}

// ============================================================================
// SETUP
// ============================================================================
void setup() {
  Serial.begin(115200);
  buildUniqueClientId();

  pinMode(RELAY_PIN, OUTPUT);
  digitalWrite(RELAY_PIN, LOW);
  pinMode(OTA_TRIGGER_PIN, INPUT_PULLUP);

  analogSetPinAttenuation(PH_PIN, ADC_11db);
  analogSetPinAttenuation(TURB_PIN, ADC_11db);
  analogSetPinAttenuation(TDS_PIN, ADC_11db);

  Wire.begin(I2C_SDA, I2C_SCL);
  delay(250);

  lcd.init();
  lcd.backlight();
  playStartupSplash();

  char hwStatus[21];
  snprintf(hwStatus, sizeof(hwStatus), "ID:%s NVS Load", DEVICE_CODE);
  updateBootScreen("Muat Kalibrasi...", hwStatus, 10);
  loadCalibrationFromNVS();

  snprintf(hwStatus, sizeof(hwStatus), "ID:%s | HOME", DEVICE_CODE);
  updateBootScreen("Inisialisasi RTC...", hwStatus, 25);
  for (int i = 0; i < 3; i++) {
    if (rtc.begin()) {
      isRtcAvailable = true;
      break;
    }
    delay(100);
  }
  if (isRtcAvailable && rtc.isrunning()) {
    DateTime rtcNow = rtc.now();
    if (rtcNow.year() >= 2024 && rtcNow.year() < 2100) {
      baseUnixTime = rtcNow.unixtime();
      baseSyncMillis = millis();
      isTimeValid = true; // Tetap sync NTP di loop untuk koreksi drift
    }
  } else {
    Serial.println("[RTC] DS1307 tidak terdeteksi, memakai NTP/HTTP/NITZ.");
  }

  ds18b20.begin();
  ds18b20.setWaitForConversion(false);

  snprintf(hwStatus, sizeof(hwStatus), "RTC:%s | BUF:RAM",
           isRtcAvailable ? "OK" : "NTP");
  updateBootScreen("Buffer RAM Siap!", hwStatus, 40);
  delay(200);

  updateBootScreen("Menyiapkan SIM800...", hwStatus, 55);

  SerialSIM.begin(9600, SERIAL_8N1, SIM_RX, SIM_TX);
  delay(2500);

  if (modem.restart()) {
    modem.sendAT("+CLTS=1");
    modem.waitResponse();

    updateBootScreen("Mencari Sinyal...", hwStatus, 70);
    if (modem.waitForNetwork(60000L)) {
      updateBootScreen("Menyambung Data...", hwStatus, 85);
      if (modem.gprsConnect(SIM_APN, "", "")) {
        Serial.println("[MODEM] GPRS terhubung!");
        updateBootScreen("Sinkronisasi Waktu..", hwStatus, 95);
        syncTimeFromNetwork();
        modemCsq = modem.getSignalQuality();
      } else {
        Serial.println("[MODEM] Gagal GPRS.");
      }
    } else {
      Serial.println("[MODEM] Timeout menunggu sinyal.");
    }
  } else {
    Serial.println("[MODEM] Gagal inisialisasi SIM800.");
  }

  mqtt.setServer(MQTT_SERVER, MQTT_PORT);
  mqtt.setBufferSize(1024);
  mqtt.setSocketTimeout(20);
  mqtt.setKeepAlive(60);
  mqtt.setCallback(mqttCallback);

  initWatchdog();

  updateBootScreen("Sistem Siap!", hwStatus, 100);
  delay(500);

  relayTimer = millis();
  lcdTimer   = millis();
  lcdSlide   = -1;
}

// ============================================================================
// MAIN LOOP
// ============================================================================
void loop() {
  esp_task_wdt_reset();

  // Cek pemicu Maintenance Web OTA (tombol BOOT atau perintah MQTT)
  checkOtaButton();
  if (pendingOtaMode) {
    pendingOtaMode = false;
    enterOtaMode();
  }

  // Manajemen koneksi seluler, NTP/HTTP resync, & MQTT
  unsigned long now = millis();
  if (!modem.isGprsConnected()) {
    if (now - lastGprsReconnectAttempt >= GPRS_RETRY_MS) {
      lastGprsReconnectAttempt = now;
      gprsFailCount++;
      Serial.printf("[MODEM] Data terputus, reconnect (%u/%u)...\n", gprsFailCount, GPRS_MAX_FAIL_RESTART);
      if (gprsFailCount >= GPRS_MAX_FAIL_RESTART) {
        Serial.println("[MODEM] Batas gagal tercapai, merestart SIM800...");
        esp_task_wdt_reset();
        modem.restart();
        modem.sendAT("+CLTS=1");
        modem.waitResponse();
        gprsFailCount = 0;
      }
      if (modem.isNetworkConnected() || modem.waitForNetwork(15000L)) {
        esp_task_wdt_reset();
        if (modem.gprsConnect(SIM_APN, "", "")) {
          Serial.println("[MODEM] GPRS tersambung kembali!");
          gprsFailCount = 0;
        }
      }
    }
  } else {
    gprsFailCount = 0;

    bool needTimeSync = (!isNetTimeSynced && (now - lastTimeSyncAttempt >= TIME_RETRY_MS)) ||
                        (isNetTimeSynced && (now - lastTimeSyncSuccess >= TIME_RESYNC_MS));
    if (needTimeSync) {
      lastTimeSyncAttempt = now;
      esp_task_wdt_reset();
      syncTimeFromNetwork();
    }

    if (!mqtt.connected()) {
      if (now - lastMqttReconnectAttempt >= MQTT_RETRY_MS) {
        lastMqttReconnectAttempt = now;
        esp_task_wdt_reset();
        if (reconnectMQTT()) {
          lastMqttReconnectAttempt = 0;
        }
      }
    } else {
      mqtt.loop();
    }
  }

  // Siklus pembacaan sensor 10 detik:
  // Detik 9: nyalakan relay TDS & mulai konversi asinkron DS18B20 (750ms)
  // Detik 10: baca semua sensor (relay dimatikan tepat sesudah baca ADC) -> kirim MQTT / buffer RAM
  if (!isTdsOn && (millis() - relayTimer >= SAMPLE_OFF_MS)) {
    digitalWrite(RELAY_PIN, HIGH);
    ds18b20.requestTemperatures();
    isTdsOn = true;
    relayTimer = millis();
  } else if (isTdsOn && (millis() - relayTimer >= SAMPLE_ON_MS)) {
    readAllSensors();
    isTdsOn = false;
    relayTimer = millis();

    processAndSendData();
  }

  updateLCD();
}