//Kütüphaneler ve Pinler
//***************************************************************//
#define BUTTON_PIN 14
#define BUZZER_PIN 32
#define TRIG_YATAY_PIN 19
#define ECHO_YATAY_PIN 21
#define TRIG_DIKEY_PIN 23
#define ECHO_DIKEY_PIN 22
#define MAX_DISTANCE 200
#define Y_BUF_SIZE 5

#include <Arduino.h>
#include <NewPing.h>
#include <FS.h>
#include <SPIFFS.h>
#include <WiFi.h>
#include <WebServer.h>
//***************************************************************//
const char* AP_SSID = "Gait_Analysis_Device"; 
const char* AP_PASSWORD = "password123";

WebServer server(80);
NewPing sonar_yatay(TRIG_YATAY_PIN, ECHO_YATAY_PIN, MAX_DISTANCE);
NewPing sonar_dikey(TRIG_DIKEY_PIN, ECHO_DIKEY_PIN, MAX_DISTANCE);

//Global Sabitler ve Ayarlar
//***************************************************************//
// --- SİSTEM VE DOSYA AYARLARI ---
const char* MASTER_LOG_FILE = "/GaitAnalysis.csv";
bool calibrated = false;
unsigned long powerOnTime = 0;
const unsigned long autoCalDelay = 20000; // 20 sn otomatik kalibrasyon süresi

// --- SENSÖR LİMİTLERİ VE ZAMAN AŞIMI (TIMEOUT) ---
const float MAX_REASONABLE_DISTANCE_YATAY = 100.0;
const float MAX_REASONABLE_DISTANCE_DIKEY = 50.0;
const unsigned long SENSOR_TIMEOUT = 500;
static unsigned long lastValidReadTime = 0;
static float last_valid_distance_yatay = 0.0;
static float last_valid_distance_dikey = 0.0;

// --- KALİBRASYON (BASELINE) DEĞİŞKENLERİ ---
float baseline_yatay = 0;
float baseline_dikey = 0;

// --- BUTON VE TİTREŞİM (DEBOUNCE) KORUMASI ---
bool lastButtonState = HIGH;
unsigned long lastDebounceTime = 0;
const unsigned long debounceDelay = 50;

// --- İŞİTSEL GERİ BİLDİRİM (BUZZER) PARAMETRELERİ ---
const int FREQ_KALKIS = 2000;  // 2000 Hz (Tiz - Lift-off/Kalkış)
const int DUR_KALKIS = 100;    // 100 ms
const int FREQ_INIS = 500;     // 500 Hz (Kalın/Bas - Heel-strike/İniş)
const int DUR_INIS = 150;      // 150 ms

// ==========================================================
// --- ALGORİTMA EŞİK DEĞERLERİ VE DURUM DEĞİŞKENLERİ ---
// ==========================================================

// -- ORTAK ZAMANLAMA --
unsigned long startTime = 0;

// -- DİKEY EKSEN (KALKIŞ VE TOPUK VURUŞU) KONTROLLERİ --
int kalkisCount = 0;
int stepCountDikey = 0;
unsigned long checkStartTime = 0;
float checkStartDist = 0;
unsigned long lastKalkisTime = 0;
unsigned long upStartTime = 0;
unsigned long lastStepTime = 0;

float lastDikeyDist = 0;
int risingCount = 0;

const int REQUIRED_RISE_COUNT = 2;
const float MIN_RISE_DELTA = 0.5;
const unsigned long minUpTime = 150; //300
const unsigned long KALKIS_DELAY_REBOUND = 200;
const unsigned long STEP_DELAY_REBOUND_FLOOR = 250; //500
float tolerance = 1.5;

// -- YATAY EKSEN (BACAK SALINIMI) KONTROLLERİ --
int stepCountYatay = 0;
int stableReturnCount = 0;
unsigned long yatayDebounceTime = 0;
unsigned long lastYatayTime = 0;

const int REQUIRED_STABILITY_COUNT = 3;
const unsigned long YATAY_DELAY_REBOUND = 100;
float yatay_tolerance = 4.0;
float minStepDistanceYatay = 5.0;
const float RETURN_TOL_HIGH = 4.0; 
const float RETURN_TOL_LOW = 3.0;

const float YATAY_PRE_TRIGGER = 5.0;
const float YATAY_FULL_TRIGGER = 15.0;
unsigned long lastLogicTime = 0;
const unsigned long logicInterval = 50;
//***************************************************************//


//Özel veri tipleri enum DikeyStepState vb
//***************************************************************//
// --- DURUM MAKİNELERİ (FSM) ENUMLARI ---
enum DikeyStepState { D_IDLE, D_CHECK, D_UP, D_LANDING, D_DOWN, D_COOL_DOWN };
DikeyStepState dikeyStepState = D_IDLE;

enum YatayStepState { Y_IDLE, Y_CHECK, Y_AWAY, Y_RETURNED }; 
YatayStepState yatayStepState = Y_IDLE;

enum SystemState { WAITING, RUNNING };
SystemState systemState = WAITING;
//***************************************************************//

void handleLogFile(const char* filename) {
  File file = SPIFFS.open(filename, FILE_READ);
  if (!file) {
    server.send(404, "text/plain", "Dosya bulunamadi!");
    return;
  }
  server.sendHeader("Content-Disposition", String("attachment; filename=") + filename);
  server.sendHeader("Connection", "close");
  server.streamFile(file, "text/csv");
  file.close();
  Serial.printf("%s dosyasi indirildi.\n", filename);
}

void handleLogYatay() { handleLogFile("/log_yatay.csv"); }
void handleLogDikey() { handleLogFile("/log_dikey.csv"); }
void handleBaselineConfig() { handleLogFile("/baseline_config.csv"); }
void handleDikeySteps() { handleLogFile("/dikey_steps.csv"); }
void handleYataySteps() { handleLogFile("/yatay_steps.csv"); }
void handleDikeyKalkis() { handleLogFile("/dikey_kalkis.csv"); }
void handleGaitAnalysis() { handleLogFile("/GaitAnalysis.csv"); }


//Global Nesneler ve Durum Değişkenleri



//Alt Modüller
//1.Veri kayıt(Logging Modülü):LogSystemData,SPIFFS dosya açma fonksiyonları
void logSystemData(unsigned long now, float distHorizontal, float distVertical, String eventType, int eventCount, int eventCode) {
  float elapsedSec = (now - startTime) / 1000.0;
  
  File f = SPIFFS.open(MASTER_LOG_FILE, FILE_APPEND);
  if (f) {
    f.printf("%.2f,%.2f,%.2f,%d,%d,%s\n",
             elapsedSec, distHorizontal, distVertical, eventCode, eventCount, eventType.c_str());
    f.close();
  } else {
    Serial.println("[ERROR] Master Log yazilamadi!");
  }
  
  Serial.printf("T:%.2f | Y:%.1f | D:%.1f | Code:%d | Event: %s\n", 
                elapsedSec, distHorizontal, distVertical, eventCode, eventType.c_str());
}
//2.Sensör Modülü(readDistanceYatay,readFilterSensors,calibrateBaseline)
float readDistanceYatay() {
  unsigned int duration = sonar_yatay.ping();
  if (duration == 0) return 0.0;
  
  float dist = (duration / 2.0) * 0.0343;
  // 🛑 GÜRÜLTÜ FİLTRESİ: 2cm altı fiziksel olarak imkansız (sensör hatası)
  if (dist < 2.0) return 0.0;
  return dist;
}

float readDistanceDikey() {
  unsigned int duration = sonar_dikey.ping();
  if (duration == 0) return 0.0;
  return (duration / 2.0) * 0.0343;
}

void readAndFilterSensors(unsigned long now, float &distHorizontal, float &distVertical) {
  float rawYatay = readDistanceYatay();
  float rawDikey = readDistanceDikey();

  // Yatay Sensör Timeout ve Gürültü Kontrolü
  if (rawYatay == 0 || rawYatay > MAX_REASONABLE_DISTANCE_YATAY) {
    if (now - lastValidReadTime > SENSOR_TIMEOUT) {
      distHorizontal = baseline_yatay; 
    } else {
      distHorizontal = (last_valid_distance_yatay != 0) ? last_valid_distance_yatay : baseline_yatay;
    }
  } else {
    distHorizontal = rawYatay;
    last_valid_distance_yatay = distHorizontal;
    lastValidReadTime = now;
  }

  // Dikey Sensör Kontrolü
  if (rawDikey <= 0 || rawDikey > MAX_REASONABLE_DISTANCE_DIKEY) {
    distVertical = (last_valid_distance_dikey != 0) ? last_valid_distance_dikey : rawDikey;
  } else {
    distVertical = rawDikey;
    last_valid_distance_dikey = distVertical;
  }

  // Baseline Titreşim Filtresi
  if (abs(distHorizontal - baseline_yatay) < 1.0) distHorizontal = baseline_yatay;
  if (abs(distVertical - baseline_dikey) < tolerance) distVertical = baseline_dikey;

  // Ham Veri Kaydı (Raw Logging)
  float elapsedSec = (now - startTime) / 1000.0;
  File dfile_y = SPIFFS.open("/log_yatay.csv", FILE_APPEND);
  if (dfile_y) { dfile_y.printf("%.2f,%.2f\n", elapsedSec, distHorizontal); dfile_y.close(); }
  
  File dfile_d = SPIFFS.open("/log_dikey.csv", FILE_APPEND);
  if (dfile_d) { dfile_d.printf("%.2f,%.2f\n", elapsedSec, distVertical); dfile_d.close(); }
}

void calibrateBaseline(const char* triggerSource) {
  if (systemState != WAITING) return;

  long sum_y = 0;
  long sum_d = 0;
  int validCount = 0;
  const int samples = 20;

  Serial.printf("Kalibrasyon basliyor (%s)...\n", triggerSource);

  for (int i = 0; i < samples; i++) {
    float d_y = readDistanceYatay();
    float d_d = readDistanceDikey();

    if (d_y > 0 && d_y < MAX_REASONABLE_DISTANCE_YATAY && d_d > 0 && d_d < MAX_REASONABLE_DISTANCE_DIKEY) {
      sum_y += d_y;
      sum_d += d_d;
      validCount++;
    }
    delay(100);
  }

  if (validCount > 0) {
    baseline_yatay = (float)sum_y / validCount;
    baseline_dikey = (float)sum_d / validCount;

    last_valid_distance_yatay = baseline_yatay;
    last_valid_distance_dikey = baseline_dikey;

    calibrated = true;
    systemState = RUNNING;
    startTime = millis();

    Serial.println("✅ Kalibrasyon Basarili!");
    Serial.printf("   YATAY BL: %.2f cm | DIKEY BL: %.2f cm\n", baseline_yatay, baseline_dikey);

    tone(BUZZER_PIN, 1500, 300); // İşlem tamamlandı sesi

    // --- DOSYALARI SIFIRLA VE BAŞLIKLARI (HEADER) YAZ ---
    if (SPIFFS.exists(MASTER_LOG_FILE)) SPIFFS.remove(MASTER_LOG_FILE);

    File f_master = SPIFFS.open(MASTER_LOG_FILE, FILE_WRITE);
    if (f_master) {
      f_master.println("Time(s),Dist_Yatay(cm),Dist_Dikey(cm),EventCode,Event_Count,Event_Type");
      f_master.close();
      Serial.println("✅ GaitAnalysis.csv (Master Log) SIFIRLANDI ve Yeni Deneye Hazir.");
    }

    File f_base = SPIFFS.open("/baseline_config.csv", FILE_WRITE);
    if (f_base) {
      f_base.println("Sensor,Avg_Distance(cm),Timestamp(ms)");
      f_base.printf("Yatay,%.2f,%lu\n", baseline_yatay, startTime);
      f_base.printf("Dikey,%.2f,%lu\n", baseline_dikey, startTime);
      f_base.close();
    }

    // Alt Dosyaları Başlat
    File f_ds = SPIFFS.open("/dikey_steps.csv", FILE_WRITE);
    if (f_ds) { f_ds.println("Step,Time(s)"); f_ds.close(); }

    File f_ys = SPIFFS.open("/yatay_steps.csv", FILE_WRITE);
    if (f_ys) { f_ys.println("Yatay_Event,Time(s)"); f_ys.close(); }

    File f_dk = SPIFFS.open("/dikey_kalkis.csv", FILE_WRITE);
    if (f_dk) { f_dk.println("Kalkis_Event,Time(s)"); f_dk.close(); }

    File f_ly = SPIFFS.open("/log_yatay.csv", FILE_WRITE);
    if (f_ly) { f_ly.println("Time(s),Distance_YATAY(cm)"); f_ly.close(); }

    File f_ld = SPIFFS.open("/log_dikey.csv", FILE_WRITE);
    if (f_ld) { f_ld.println("Time(s),Distance_DIKEY(cm)"); f_ld.close(); }

  } else {
    Serial.println("❌ Kalibrasyon basarisiz!");
  }
}

void checkCalibration(unsigned long now) {
  int reading = digitalRead(BUTTON_PIN);
  if (reading != lastButtonState) lastDebounceTime = now;
  
  if ((now - lastDebounceTime) > debounceDelay && reading == HIGH && lastButtonState == LOW) {
    if (systemState == WAITING) calibrateBaseline("Buton");
  }
  lastButtonState = reading;

  if (!calibrated && systemState == WAITING && now - powerOnTime >= autoCalDelay) {
    calibrateBaseline("Otomatik");
  }
}

bool isReturnedYatay(float d) {
  return (d >= baseline_yatay - RETURN_TOL_LOW && d <= baseline_yatay + RETURN_TOL_HIGH);
}
//3.Web Sunucu Modülü:handleDistanceCsv(o uzun HTML kodu),endpoint fonksiyonları
void handleDistanceCsv() {
  String html = R"rawliteral(
<!DOCTYPE html>
<html lang="en">
<head>
    <meta charset="UTF-8">
    <meta name="viewport" content="width=device-width, initial-scale=1.0">
    <title>Gait Analysis Data Dashboard</title>
    <style>
        body { 
            font-family: 'Segoe UI', Tahoma, Geneva, Verdana, sans-serif; 
            background-color: #f4f7f6; 
            display: flex; 
            align-items: center; 
            justify-content: center; 
            min-height: 100vh; 
            margin: 0; 
        }
        .container { 
            background: #ffffff; 
            padding: 40px; 
            border-radius: 12px; 
            box-shadow: 0 8px 24px rgba(0,0,0,0.1); 
            text-align: center; 
            width: 90%; 
            max-width: 450px; 
        }
        h1 { color: #2c3e50; font-size: 24px; margin-bottom: 10px; }
        p { color: #7f8c8d; font-size: 14px; margin-bottom: 25px; }
        a { 
            display: block; 
            text-decoration: none; 
            padding: 14px 20px; 
            margin: 10px 0; 
            border-radius: 8px; 
            font-weight: 600; 
            color: #ffffff; 
            transition: transform 0.2s, box-shadow 0.2s; 
        }
        a:hover { 
            transform: translateY(-2px); 
            box-shadow: 0 4px 10px rgba(0,0,0,0.15); 
        }
        .btn-main { background-color: #27ae60; font-size: 16px; }
        .btn-sub { background-color: #2980b9; }
        .btn-raw { background-color: #95a5a6; font-size: 13px; }
        .footer { margin-top: 25px; font-size: 12px; color: #bdc3c7; }
    </style>
</head>
<body>
    <div class="container">
        <h1>🏃‍♂️ Gait Analysis Dashboard</h1>
        <p>Download the sensor logs recorded in the ESP32 internal memory (SPIFFS) below.</p>
        
        <a href="/GaitAnalysis.csv" class="btn-main">📥 Master Log (All Data - GaitAnalysis.csv)</a>
        
        <hr style="border: 0; border-top: 1px solid #ecf0f1; margin: 25px 0;">
        
        <a href="/dikey_kalkis.csv" class="btn-sub">📊 Vertical Axis: Lift-off Events</a>
        <a href="/dikey_steps.csv" class="btn-sub">📊 Vertical Axis: Heel-Strike Events</a>
        <a href="/yatay_steps.csv" class="btn-sub">📊 Horizontal Axis: Leg Swing Events</a>
        
        <div style="margin-top: 25px;">
            <a href="/log_yatay.csv" class="btn-raw">Raw Horizontal Sensor Data</a>
            <a href="/log_dikey.csv" class="btn-raw">Raw Vertical Sensor Data</a>
            <a href="/baseline_config.csv" class="btn-raw">Calibration (Baseline) Config</a>
        </div>
        
        <div class="footer">IoT Based Gait Analysis System - ESP32 Web Server</div>
    </div>
</body>
</html>
)rawliteral";

  server.send(200, "text/html", html);
}
//Ana Beyin(Core Logic):
// ==========================================================
// --- ANA BEYİN (CORE LOGIC) ---
// ==========================================================
void runVerticalFSM(unsigned long now, float distVertical, String &eventType, int &eventCount, int &eventCode) {
  float LIFT_TOLERANCE = 2.0; float LAND_TOLERANCE = 1.5; 
  switch (dikeyStepState) {
    case D_IDLE: {
      if (distVertical > baseline_dikey + 1.0) {
        if (distVertical > lastDikeyDist + MIN_RISE_DELTA) risingCount++; else risingCount = 0;
        if (risingCount >= REQUIRED_RISE_COUNT) {
          checkStartTime = now; checkStartDist = distVertical; kalkisCount++;
          tone(BUZZER_PIN, FREQ_KALKIS, DUR_KALKIS); eventType = "KALKIS"; eventCount = kalkisCount; eventCode = 1;
          float eventTime = (now - startTime) / 1000.0; 
          File file_k = SPIFFS.open("/dikey_kalkis.csv", FILE_APPEND);
          if (file_k) { file_k.printf("%d,%.2f,%.2f\n", kalkisCount, eventTime, distVertical); file_k.close(); }
          dikeyStepState = D_UP; upStartTime = now; risingCount = 0;
        }
      } else risingCount = 0;
      lastDikeyDist = distVertical; 
      break;
    }

    case D_CHECK: {
      if (distVertical > baseline_dikey + LIFT_TOLERANCE) {
        if (now - lastKalkisTime > KALKIS_DELAY_REBOUND) {
          kalkisCount++; lastKalkisTime = checkStartTime; float elapsedSec_kalkis = (checkStartTime - startTime) / 1000.0;
          File file_k = SPIFFS.open("/dikey_kalkis.csv", FILE_APPEND); if (file_k) { file_k.printf("%d,%.2f\n", kalkisCount, elapsedSec_kalkis); file_k.close(); }
        }
        dikeyStepState = D_UP; upStartTime = now;
      } else if (distVertical <= baseline_dikey + 0.5) dikeyStepState = D_IDLE;
      break;
    }

    case D_UP: {
      if (distVertical <= baseline_dikey + tolerance) {
        if (now - upStartTime >= minUpTime) { dikeyStepState = D_LANDING; lastStepTime = now; } else dikeyStepState = D_IDLE;
      } 
      break;
    }

    case D_LANDING: {
      if (distVertical > baseline_dikey + tolerance + 5.0) dikeyStepState = D_UP;
      else if (now - lastStepTime > 100) { if (distVertical <= baseline_dikey + tolerance ) dikeyStepState = D_DOWN; else dikeyStepState = D_UP; }
      break;
    }

    case D_DOWN: {
      stepCountDikey++; float eventTime = (now - startTime) / 1000.0;
      File file = SPIFFS.open("/dikey_steps.csv", FILE_APPEND); if (file) { file.printf("%d,%.2f\n", stepCountDikey, eventTime); file.close(); }
      File dfile_log = SPIFFS.open("/log_dikey.csv", FILE_APPEND); if (dfile_log) { dfile_log.printf("%.2f,%.2f\n", eventTime, distVertical); dfile_log.close(); }
      tone(BUZZER_PIN, FREQ_INIS, DUR_INIS); eventType = "HEEL_STRIKE"; eventCount = stepCountDikey; eventCode = 2;
      lastStepTime = now; dikeyStepState = D_COOL_DOWN; 
      break;
    }

    case D_COOL_DOWN: {
      if (now - lastStepTime > STEP_DELAY_REBOUND_FLOOR) dikeyStepState = D_IDLE; 
      break;
    }
  }
}

void runHorizontalFSM(unsigned long now, float distHorizontal, String &eventType, int &eventCount, int &eventCode) {
  switch (yatayStepState) {
    case Y_IDLE: {
      if (distHorizontal > baseline_yatay + YATAY_PRE_TRIGGER) { yatayStepState = Y_CHECK; yatayDebounceTime = now; } 
      break;
    }
    case Y_CHECK: {
      if (distHorizontal > baseline_yatay + YATAY_FULL_TRIGGER) { yatayStepState = Y_AWAY; yatayDebounceTime = now; } 
      else if (distHorizontal <= baseline_yatay + yatay_tolerance) { yatayStepState = Y_IDLE; } 
      else { if (now - yatayDebounceTime > 300) yatayStepState = Y_IDLE; } 
      break;
    }
    case Y_AWAY: {
      if (distHorizontal <= baseline_yatay + yatay_tolerance) { yatayStepState = Y_RETURNED; yatayDebounceTime = now; } 
      else { if (now - yatayDebounceTime > 2000) yatayStepState = Y_IDLE; } 
      break;
    }
    case Y_RETURNED: {
      if (isReturnedYatay(distHorizontal)) {
        stableReturnCount++; if (stableReturnCount > REQUIRED_STABILITY_COUNT) stableReturnCount = REQUIRED_STABILITY_COUNT;
        if (stableReturnCount >= REQUIRED_STABILITY_COUNT) {
          if (now - yatayDebounceTime >= YATAY_DELAY_REBOUND) {
            stepCountYatay++; lastYatayTime = now; float elapsedSec = (now - startTime) / 1000.0;
            File file_y = SPIFFS.open("/yatay_steps.csv", FILE_APPEND); if (file_y) { file_y.printf("%d,%.2f\n", stepCountYatay, elapsedSec); file_y.close(); }
            if (eventType == "None") { eventType = "LEG_SWING"; eventCount = stepCountYatay; eventCode = 3; } 
            else { eventType += "_&_SWING"; eventCode = 4; }
            yatayStepState = Y_IDLE; stableReturnCount = 0;
          }
        }
      } else { stableReturnCount = 0; if (distHorizontal > baseline_yatay + minStepDistanceYatay) { yatayStepState = Y_AWAY; yatayDebounceTime = now; } }
      break;
    }
  }
}

//Motor(Setup ve Loop)

void setup() {
  // 1. Initialize Serial Communication
  Serial.begin(115200);
  delay(1000); 
  Serial.println("\n\n--- GAIT ANALYSIS SYSTEM INITIALIZATION ---");

  // 2. Configure Hardware Pins
  pinMode(BUTTON_PIN, INPUT);
  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);

  pinMode(TRIG_YATAY_PIN, OUTPUT);
  pinMode(ECHO_YATAY_PIN, INPUT);
  pinMode(TRIG_DIKEY_PIN, OUTPUT);
  pinMode(ECHO_DIKEY_PIN, INPUT);

  powerOnTime = millis();

  // 3. Mount SPIFFS (Internal Flash Storage)
  if (!SPIFFS.begin(true)) {
    Serial.println("[ERROR] SPIFFS Mount Failed! Formatting...");
    SPIFFS.format();
  } else {
    Serial.println("[OK] SPIFFS File System Mounted.");
  }

  // 4. Initialize WiFi (SoftAP Mode)
  WiFi.softAP(AP_SSID, AP_PASSWORD);
  Serial.print("[OK] Access Point Started. IP: ");
  Serial.println(WiFi.softAPIP());

  // 5. Configure Web Server Endpoints
  server.on("/", handleDistanceCsv);
  server.on("/dikey_steps.csv", HTTP_GET, handleDikeySteps);
  server.on("/dikey_kalkis.csv", HTTP_GET, handleDikeyKalkis);
  server.on("/yatay_steps.csv", HTTP_GET, handleYataySteps);
  server.on("/log_yatay.csv", HTTP_GET, handleLogYatay);
  server.on("/log_dikey.csv", HTTP_GET, handleLogDikey);
  server.on("/baseline_config.csv", HTTP_GET, handleBaselineConfig);
  server.on("/GaitAnalysis.csv", HTTP_GET, handleGaitAnalysis);

  server.begin();
  Serial.println("[OK] HTTP Web Server Started.");
  Serial.printf("[INFO] Auto-calibration will start in %lu seconds...\n", autoCalDelay / 1000);
}
void loop() {
  server.handleClient(); // Yüksek öncelikli web sunucu dinleyicisi

  unsigned long now = millis();
  if (now - lastLogicTime >= logicInterval) {
    lastLogicTime = now;

    // 1. Kalibrasyon Kontrolü
    checkCalibration(now);
    if (!calibrated || systemState != RUNNING) return;

    if (now < startTime) now = millis(); // Zamanlayıcı düzeltmesi

    // 2. Sensör Okuma ve Gürültü Filtreleme
    float distHorizontal, distVertical;
    readAndFilterSensors(now, distHorizontal, distVertical);

    // 3. Olay (Event) Değişkenleri
    String eventType = "None";
    int eventCount = 0;
    int eventCode = 0;

    // 4. Durum Makinelerini (FSM) Çalıştır
    runVerticalFSM(now, distVertical, eventType, eventCount, eventCode);
    runHorizontalFSM(now, distHorizontal, eventType, eventCount, eventCode);

    // 5. Verileri SPIFFS'e Kaydet ve Seri Port'a Yazdır
    logSystemData(now, distHorizontal, distVertical, eventType, eventCount, eventCode);
  }
}