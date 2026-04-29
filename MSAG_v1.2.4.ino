#include <WiFi.h>
#include <AsyncTCP.h>
#include <ESPAsyncWebServer.h>
#include <ArduinoJson.h> 
#include <LittleFS.h>
#include <SPI.h>
#include <ESPmDNS.h>      
#define ELEGANTOTA_USE_ASYNC_WEBSERVER 1
#include <ElegantOTA.h>
#include <time.h> 
#include <WiFiClientSecure.h>
#include <HTTPClient.h>

// NASZE WŁASNE MODUŁY
#include "Config.h"
#include "Globals.h"
#include "Indicators.h"
#include "Meter.h"
#include "SerialLogger.h"

// ====================================================================
// FAKTYCZNE DEKLARACJE ZMIENNYCH GLOBALNYCH
// ====================================================================
volatile float p_total = 0.0;
volatile float ema_p_total = 0.0;
volatile float docelowa_moc_pct = 0.0; 
float pi_integral = 0.0f; // Całka z błędu dla regulatora PI
volatile int aktualne_pwm = 0;
bool tryb_auto = true;
bool tryb_awaryjny = false;
bool wifi_connected = false;
float ssr_v = 0.0;
double total_export_kwh = 0.0;
double total_import_kwh = 0.0;
volatile bool force_off_test = false;

// Zmienne sieci zadeklarowane w Globals.h
float phase_voltage[3] = {0, 0, 0};
float phase_current[3] = {0, 0, 0};
float phase_power[3] = {0, 0, 0};
float phase_angle[3] = {0, 0, 0};
uint16_t diag_sys_status0 = 0, diag_raw_i1 = 0, diag_raw_i2 = 0, diag_raw_i3 = 0;

Preferences nvm;
Adafruit_NeoPixel rgb_led(NUMPIXELS, PIN_RGB, NEO_GRB + NEO_KHZ800);
PendingRecord syncQueue[24];
int queue_size = 0;

// ====================================================================
// ZMIENNE I TABLICE AUTOKALIBRACJI (v1.2.4)
// ====================================================================
float calib_pwr[21];
int calib_pwm[21];
bool is_calibrated = false;

// ====================================================================
// OBIEKTY I ZMIENNE TYLKO DLA TEGO PLIKU
// ====================================================================
AsyncWebServer server(80);
AsyncWebSocket ws("/ws");
SemaphoreHandle_t spiMutex = NULL;
const float EMA_ALPHA = 0.4;
float p_max_heater = 0.0;
double today_export_kwh = 0.0, today_import_kwh = 0.0;
float live_history[60];
unsigned long last_ws_update = 0;
unsigned long last_google_try = 0;
unsigned long last_led_update = 0;
unsigned long awaryjny_timer = 0;
unsigned long last_wifi_attempt = 0;

// ====================================================================
// PARAMETRY REGULATORA PI I LINEARYZACJI
// ====================================================================
const float TARGET_NET_POWER = -30.0f; // Cel: 30W eksportu 
const float PI_KP = 0.02f;             // Wzmocnienie proporcjonalne
const float PI_KI = 0.005f;            // Wzmocnienie całkujące
const float V_FEEDBACK_GAIN = 50.0f;   // Szybkość korekty PWM względem SSR_SENSE

// Domyślna tablica VOLT_LUT używana, gdy układ nie jest skalibrowany
const float VOLT_LUT[11] = {
    0.00, 2.40, 3.10, 3.75, 4.35, 5.00, 5.65, 6.25, 6.90, 7.60, 10.00
};

// ====================================================================
// KLASA KALIBRATORA GRZAŁKI
// ====================================================================
enum CalibState {
    CALIB_IDLE, CALIB_COOLDOWN, CALIB_BASELINE, CALIB_STEP_WAIT, CALIB_STEP_MEASURE, CALIB_DONE, CALIB_ERROR
};

class HeaterCalibrator {
private:
    CalibState state = CALIB_IDLE;
    unsigned long timer = 0;
    
    const int num_steps = 21;          // Co 5% PWM
    const int cooldown_ms = 15000;     // Czas na ostygnięcie
    const int step_wait_ms = 5000;     // Czas na stabilizację filtru/napięcia
    const int step_measure_ms = 8000;  // Czas uśredniania mocy
    float anomaly_threshold = 400.0f;  

    int current_step = 0;
    float baseline_power = 0.0f;
    float step_sum = 0.0f, step_sum_sq = 0.0f;
    int step_samples = 0;
    float last_heater_power = 0.0f;

public:
    int current_pwm_output = 0;

    void start() {
        state = CALIB_COOLDOWN;
        current_pwm_output = 0;
        timer = millis();
        
        // POBRANIE GLOBALNEJ ZMIENNEJ (Z DIP SWITCHY)
        extern float p_max_heater; 
        anomaly_threshold = (p_max_heater * 0.15f) + 100.0f;
        
        Serial.println("\n[KALIBRACJA] === ROZPOCZĘCIE PROCESU ===");
        Serial.printf("[KALIBRACJA] Moc zadeklarowana (DIP): %.0f W | Próg błędu: %.0f W\n", p_max_heater, anomaly_threshold);
        Serial.println("[KALIBRACJA] KROK 1/4: Schładzanie grzałki (15 sek)...");
    }

    void abort(String reason) {
        state = CALIB_ERROR;
        current_pwm_output = 0;
        Serial.println("\n[KALIBRACJA] !!! PRZERWANO !!!");
        Serial.println("[KALIBRACJA] Powód: " + reason);
    }

    void update(float p_total_read) {
        switch (state) {
            case CALIB_IDLE: case CALIB_DONE: case CALIB_ERROR: break;

            case CALIB_COOLDOWN:
                if (millis() - timer >= cooldown_ms) {
                    state = CALIB_BASELINE; step_sum = 0.0f; step_sum_sq = 0.0f; step_samples = 0; timer = millis();
                    Serial.println("[KALIBRACJA] KROK 2/4: Pomiar naturalnego tła domu (10 sek)...");
                }
                break;

            case CALIB_BASELINE:
                step_sum += p_total_read; step_sum_sq += (p_total_read * p_total_read); step_samples++;
                if (millis() - timer >= 10000) {
                    baseline_power = step_sum / step_samples;
                    float variance = (step_sum_sq / step_samples) - (baseline_power * baseline_power);
                    float std_dev = variance > 0 ? sqrt(variance) : 0.0f;
                    Serial.printf("[KALIBRACJA] Tło domu zmierzone: %.2f W (szum: ±%.2f W)\n", baseline_power, std_dev);
                    Serial.println("[KALIBRACJA] KROK 3/4: Rozpoczęcie przemiatania PWM...");
                    
                    current_step = 0; last_heater_power = 0.0f; state = CALIB_STEP_WAIT; timer = millis();
                }
                break;

            case CALIB_STEP_WAIT:
                current_pwm_output = (current_step * 1023) / (num_steps - 1);
                calib_pwm[current_step] = current_pwm_output; // Zapis do globalnej tablicy
                
                if (millis() - timer >= step_wait_ms) {
                    step_sum = 0.0f; step_sum_sq = 0.0f; step_samples = 0; state = CALIB_STEP_MEASURE; timer = millis();
                }
                break;

            case CALIB_STEP_MEASURE:
                step_sum += p_total_read; step_sum_sq += (p_total_read * p_total_read); step_samples++;
                if (millis() - timer >= step_measure_ms) {
                    float step_avg_power = step_sum / step_samples;
                    float heater_power = step_avg_power - baseline_power;
                    if (heater_power < 0) heater_power = 0; 
                    
                    float variance = (step_sum_sq / step_samples) - (step_avg_power * step_avg_power);
                    float std_dev = variance > 0 ? sqrt(variance) : 0.0f;

                    // Detekcja anomalii (lodówka itp)
                    if (current_step > 0 && (heater_power - last_heater_power) > anomaly_threshold) {
                        char err[64];
                        sprintf(err, "Skok mocy (+%.0f W). Przekroczono próg %.0f W.", (heater_power - last_heater_power), anomaly_threshold);
                        abort(String(err));
                        break;
                    }

                    calib_pwr[current_step] = heater_power; // Zapis do globalnej tablicy
                    last_heater_power = heater_power;

                    Serial.printf("[KALIBRACJA] Krok %2d/%d | PWM: %4d | Grzałka: %7.2f W (Szum: ±%.2f W)\n", 
                                  current_step + 1, num_steps, current_pwm_output, heater_power, std_dev);

                    current_step++;
                    if (current_step >= num_steps) {
                        state = CALIB_DONE; current_pwm_output = 0;
                        Serial.println("[KALIBRACJA] KROK 4/4: Sukces! Zapisywanie krzywej do NVM...");
                        
                        // Zapis permanentny do NVM
                        nvm.putBytes("calib_pwm", calib_pwm, sizeof(calib_pwm));
                        nvm.putBytes("calib_pwr", calib_pwr, sizeof(calib_pwr));
                        nvm.putBool("is_calibrated", true);
                        is_calibrated = true;
                        
                        Serial.println("[KALIBRACJA] Dane zapisane. Od teraz układ używa nowej matrycy autokalibracji.");
                        state = CALIB_IDLE;
                    } else {
                        state = CALIB_STEP_WAIT; timer = millis();
                    }
                }
                break;
        }
    }

    bool isRunning() { return (state != CALIB_IDLE && state != CALIB_DONE && state != CALIB_ERROR); }
};

HeaterCalibrator calibrator;

// ====================================================================
// FUNKCJE POMOCNICZE I INTERPOLACYJNE
// ====================================================================
String getUptime() {
  unsigned long secs = millis() / 1000;
  char buf[16]; snprintf(buf, sizeof(buf), "%lu:%02d:%02d", secs / 3600, (secs % 3600) / 60, secs % 60);
  return String(buf);
}

void obliczMocGrzalki() {
  p_max_heater = 0.0;
  if (digitalRead(PIN_DIP1) == LOW) p_max_heater += 4000.0;
  if (digitalRead(PIN_DIP2) == LOW) p_max_heater += 2000.0;
  if (digitalRead(PIN_DIP3) == LOW) p_max_heater += 1000.0;
  if (digitalRead(PIN_DIP4) == LOW) p_max_heater += 500.0;
  if (p_max_heater == 0) p_max_heater = 1000.0;
}

// Funkcja domyślna z v1.2.3 (bez kalibracji)
float powerToVoltage(float power_pct) {
    power_pct = constrain(power_pct, 0.0f, 100.0f);
    int idx = (int)(power_pct / 10.0f);
    if (idx >= 10) return VOLT_LUT[10];
    float rest = (power_pct - (idx * 10.0f)) / 10.0f;
    return VOLT_LUT[idx] + (rest * (VOLT_LUT[idx+1] - VOLT_LUT[idx]));
}

// Funkcja Nowa dla v1.2.4 (Skalibrowana: % Mocy -> Idealny PWM)
int getPwmFromCalibration(float moc_pct) {
    if (!is_calibrated) return 0;
    moc_pct = constrain(moc_pct, 0.0f, 100.0f);
    
    // Maksymalna zmierzona moc to ostatni punkt tabeli
    float target_power_w = (moc_pct / 100.0f) * calib_pwr[20];
    
    // Zabezpieczenie przed wyjściem za zakres
    if (target_power_w <= calib_pwr[0]) return calib_pwm[0];
    if (target_power_w >= calib_pwr[20]) return calib_pwm[20];
    
    // Przeszukiwanie i interpolacja liniowa między zapisanymi punktami testowymi
    for (int i = 0; i < 20; i++) {
        if (target_power_w >= calib_pwr[i] && target_power_w <= calib_pwr[i+1]) {
            float range_pwr = calib_pwr[i+1] - calib_pwr[i];
            if (range_pwr == 0) return calib_pwm[i]; // Zabezpieczenie dzielenia przez zero
            float fraction = (target_power_w - calib_pwr[i]) / range_pwr;
            return calib_pwm[i] + fraction * (calib_pwm[i+1] - calib_pwm[i]);
        }
    }
    return 0;
}

void polaczWiFi() {
    if (WiFi.status() == WL_CONNECTED) {
        if (!wifi_connected) {
            wifi_connected = true;
            Serial.println("\n=========================================");
            Serial.println("[WIFI] SUKCES! Polaczono z siecia.");
            Serial.print("[WIFI] Adres IP (strona WWW): ");
            Serial.println(WiFi.localIP());
            Serial.println("=========================================\n");
            MDNS.begin(HOSTNAME);
            MDNS.addService("http", "tcp", 80);
            configTzTime("CET-1CEST,M3.5.0,M10.5.0/3", "pool.ntp.org");
        }
    } else {
        if (wifi_connected) { wifi_connected = false; Serial.println("\n[WIFI] Rozlaczono!"); }
        if (millis() - last_wifi_attempt > 30000) {
            last_wifi_attempt = millis();
            WiFi.begin(WIFI_SSID, WIFI_PASS);
        }
    }
}

// ====================================================================
// TASK STEROWANIA ORAZ ODCZYTU (v1.2.4)
// ====================================================================
void ControlTask(void *pvParameters) {
    float p_meter;
    static int ssr_error_count = 0; 

    for(;;) {
        // 1. ODCZYTY Z BIBLIOTEKI 
        p_meter = licznik_atm.getTotalActivePower();
        phase_voltage[0] = licznik_atm.getVoltage(0); phase_voltage[1] = licznik_atm.getVoltage(1); phase_voltage[2] = licznik_atm.getVoltage(2);
        phase_current[0] = licznik_atm.getCurrent(0); phase_current[1] = licznik_atm.getCurrent(1); phase_current[2] = licznik_atm.getCurrent(2);
        phase_power[0] = licznik_atm.getActivePower(0); phase_power[1] = licznik_atm.getActivePower(1); phase_power[2] = licznik_atm.getActivePower(2);
        phase_angle[0] = licznik_atm.getPhaseAngle(0); phase_angle[1] = licznik_atm.getPhaseAngle(1); phase_angle[2] = licznik_atm.getPhaseAngle(2);
        diag_sys_status0 = licznik_atm.getSysStatus0();
        
        float p_sum = phase_power[0] + phase_power[1] + phase_power[2];
        p_total = (fabs(p_meter) > fabs(p_sum)) ? p_meter : p_sum;

        wypiszLogiSerial();

        // 2. WYLICZANIE EMA (Filtru wygładzającego)
        ema_p_total = (EMA_ALPHA * p_total) + ((1.0 - EMA_ALPHA) * ema_p_total);

        // 3. ODCZYT NAPIĘCIA SSR
        ssr_v = (analogRead(PIN_SSR_SENSE) * 3.3 / 4095.0) * 3.0;

        // 4. BEZPIECZEŃSTWO SSR
        if (aktualne_pwm > 512 && ssr_v < 1.0) {
            ssr_error_count++;
            if (ssr_error_count >= 3 && !tryb_awaryjny) { 
                tryb_awaryjny = true;
                awaryjny_timer = millis(); 
            }
        } else { ssr_error_count = 0; }
        
        if (tryb_awaryjny) {
            if (ssr_v > 1.5 || (aktualne_pwm == 0 && millis() - awaryjny_timer > 10000)) tryb_awaryjny = false;
        }
        
        // 5. REGULATOR PI 
        // Działa tylko jeśli jest tryb auto, nie ma awarii, i kalibrator aktualnie "nie przejmuje kierownicy"
        if (tryb_auto && !tryb_awaryjny && !force_off_test && !calibrator.isRunning()) {
            float error = TARGET_NET_POWER - ema_p_total;
            bool saturated = (docelowa_moc_pct >= 100.0f && error > 0) || (docelowa_moc_pct <= 0.0f && error < 0);
            if (!saturated) {
                pi_integral += error * 0.333f; 
            }
            docelowa_moc_pct = (error * PI_KP) + (pi_integral * PI_KI);
            docelowa_moc_pct = constrain(docelowa_moc_pct, 0.0f, 100.0f);
        }

        // 6. Awaryjne/Testowe wyłączenie
        if (force_off_test || tryb_awaryjny) {
            docelowa_moc_pct = 0.0f;
            pi_integral = 0.0f;
            aktualne_pwm = 0;
        }

        // 7. ROZWIĄZYWANIE OSTATECZNEGO SYGNAŁU PWM DO WYSTAWIENIA
        if (calibrator.isRunning()) {
            // A. Kalibracja ma absolutny priorytet, badamy obiekt, wysyłamy jej pomiary
            calibrator.update(p_total);
            aktualne_pwm = calibrator.current_pwm_output;
        } 
        else if (!force_off_test && !tryb_awaryjny) {
            // B. Normalna praca (Auto wyliczone z PI, lub Manual ze strony WWW)
            if (is_calibrated) {
                // Nowa precyzyjna krzywa wyjęta wprost z pamięci Twojej domowej instalacji!
                aktualne_pwm = getPwmFromCalibration(docelowa_moc_pct);
            } else {
                // Stary system sprzężenia zwrotnego na wypadek braku kalibracji
                float target_v = powerToVoltage(docelowa_moc_pct);
                float v_diff = target_v - ssr_v;
                if (abs(v_diff) > 0.05f) {
                    aktualne_pwm += (int)(v_diff * V_FEEDBACK_GAIN);
                }
                aktualne_pwm = constrain(aktualne_pwm, 0, 1023);
            }
        }
        
        ledcWrite(PIN_PWM_OUT, tryb_awaryjny ? 0 : aktualne_pwm);
        vTaskDelay(pdMS_TO_TICKS(333)); 
    }
}

// ====================================================================
// WEBSOCKETY I GOOGLE
// ====================================================================
void zapiszKolejkeDoNVM() {
    nvm.putInt("q_size", queue_size);
    if (queue_size > 0) nvm.putBytes("queue", syncQueue, sizeof(PendingRecord) * queue_size);
}

void dodajDoKolejki(uint32_t ts, double e, double i, bool fz) {
    if (queue_size >= 24) { for(int j=0; j<23; j++) syncQueue[j] = syncQueue[j+1]; queue_size = 23; }
    syncQueue[queue_size].timestamp = ts; syncQueue[queue_size].exp = e; syncQueue[queue_size].imp = i;
    syncQueue[queue_size].force_zero = fz; syncQueue[queue_size].is_offline = !wifi_connected; queue_size++;
    zapiszKolejkeDoNVM();
}

void rozladujKolejkeDoGoogle() {
    if (!wifi_connected || queue_size == 0) return;
    PendingRecord rec = syncQueue[0];
    char timeStr[32]; time_t t = rec.timestamp; struct tm *ti = localtime(&t);
    strftime(timeStr, sizeof(timeStr), "%d.%m.%Y %H:%M", ti);
    String timeParam = String(timeStr); timeParam.replace(" ", "%20"); 
    
    WiFiClientSecure client; client.setInsecure(); HTTPClient http;
    String url = GOOGLE_SCRIPT_URL + "?export=" + (rec.force_zero ? "0" : String(rec.exp, 3)) + 
                 "&import=" + (rec.force_zero ? "0" : String(rec.imp, 3)) + "&time=" + timeParam +
                 "&pv_active=" + String((rec.force_zero || rec.is_offline) ? 0 : 1);
    http.begin(client, url); http.setTimeout(5000); 
    http.setFollowRedirects(HTTPC_STRICT_FOLLOW_REDIRECTS);
    
    int httpCode = http.GET();
    if (httpCode == 200) { 
        Serial.println("[GOOGLE] Wysłano rekord, usuwam z kolejki.");
        for(int i=0; i<queue_size-1; i++) syncQueue[i] = syncQueue[i+1];
        queue_size--; zapiszKolejkeDoNVM();
    } else { Serial.printf("[GOOGLE] Błąd wysyłania: kod %d\n", httpCode); }
    http.end();
}

void wyslijDaneWebsocket(bool sendLive) {
  StaticJsonDocument<4096> doc;
  doc["grid_p"] = (int)p_total;
  doc["heater_pwm"] = (aktualne_pwm * 100) / 1023;
  doc["heater_active"] = (aktualne_pwm > 0); doc["ssr_v"] = ssr_v;
  doc["mode"] = tryb_auto ? "auto" : "manual"; 
  doc["uptime"] = getUptime();
  doc["fw_version"] = "v1.2.4"; 
  doc["cpu_temp"] = temperatureRead();
  doc["export_kwh"] = total_export_kwh; doc["import_kwh"] = total_import_kwh;
  doc["cloud_url"] = GOOGLE_SCRIPT_URL;
  
  JsonObject dips = doc.createNestedObject("dips");
  dips["1"] = (digitalRead(PIN_DIP1) == LOW); dips["2"] = (digitalRead(PIN_DIP2) == LOW);
  dips["3"] = (digitalRead(PIN_DIP3) == LOW); dips["4"] = (digitalRead(PIN_DIP4) == LOW);
  
  JsonArray phases = doc.createNestedArray("phases");
  for(int i = 0; i < 3; i++) {
    JsonObject phase = phases.createNestedObject();
    phase["v"] = phase_voltage[i]; phase["a"] = phase_current[i]; phase["p"] = (int)phase_power[i];
  }
  
  if (tryb_awaryjny) doc["sys_color"] = "red";
  else if (ema_p_total > 100) doc["sys_color"] = "red";
  else if (ema_p_total < -100) doc["sys_color"] = "green";
  else if (aktualne_pwm > 102) doc["sys_color"] = "orange";
  else doc["sys_color"] = "blue";
  
  struct tm ti;
  if (getLocalTime(&ti)) { char ts[10]; strftime(ts, sizeof(ts), "%H:%M:%S", &ti); doc["clock"] = String(ts); }
  
  if (sendLive) { JsonArray live = doc.createNestedArray("live_data");
    for(int i=0; i<60; i++) live.add((int)live_history[i]); 
  }
  String js; serializeJson(doc, js); ws.textAll(js);
}

void onWsEvent(AsyncWebSocket *s, AsyncWebSocketClient *c, AwsEventType t, void *a, uint8_t *d, size_t l) {
  if (t == WS_EVT_DATA) { 
    StaticJsonDocument<256> doc; if (deserializeJson(doc, d, l)) return;
    if (doc.containsKey("mode")) tryb_auto = (doc["mode"] == "auto");
    if (doc.containsKey("pwm") && !tryb_auto) {
        docelowa_moc_pct = constrain(doc["pwm"], 0, 100); 
    }
    if (doc.containsKey("cmd")) { 
      String cmd = doc["cmd"];
      if (cmd == "reboot") ESP.restart();
      else if (cmd == "reset_kwh") {
            total_export_kwh = 0; total_import_kwh = 0; today_export_kwh = 0; today_import_kwh = 0;
            nvm.putDouble("exp_kwh", 0); nvm.putDouble("imp_kwh", 0);
      }
      else if (cmd == "test_off") { force_off_test = true; }
      else if (cmd == "test_on") { force_off_test = false; }
    }
  }
}

// ====================================================================
// SETUP
// ====================================================================
void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println("\n\n========================================");
  Serial.println("MSAG PRO-C6-HYBRID - v1.2.4 AUTO-CALIB");
  Serial.println("========================================\n");
  
  spiMutex = xSemaphoreCreateMutex();
  if (spiMutex == NULL) { Serial.println("[ERROR] Brak mutexa!"); while(1) { delay(1000); } }
  
  initIndicators(); 
  pinMode(PIN_RST_OUT, OUTPUT); digitalWrite(PIN_RST_OUT, HIGH); delay(10); 
  digitalWrite(PIN_RST_OUT, LOW); delay(50); digitalWrite(PIN_RST_OUT, HIGH); delay(100);
  
  pinMode(PIN_RST_IN, INPUT_PULLUP); pinMode(PIN_SSR_SENSE, INPUT);
  pinMode(PIN_DIP1, INPUT_PULLUP); pinMode(PIN_DIP2, INPUT_PULLUP);
  pinMode(PIN_DIP3, INPUT_PULLUP); pinMode(PIN_DIP4, INPUT_PULLUP);
  
  ledcAttach(PIN_PWM_OUT, pwmFreq, pwmResolution);
  obliczMocGrzalki();
  
  nvm.begin("msag", false);
  total_export_kwh = nvm.getDouble("exp_kwh", 0.0); total_import_kwh = nvm.getDouble("imp_kwh", 0.0);
  queue_size = nvm.getInt("q_size", 0);
  if (queue_size > 0 && queue_size <= 24) nvm.getBytes("queue", syncQueue, sizeof(PendingRecord) * queue_size);
  
  // Wczytanie z pamięci statusu autokalibracji z wersji v1.2.4
  is_calibrated = nvm.getBool("is_calibrated", false);
  if (is_calibrated) {
      nvm.getBytes("calib_pwm", calib_pwm, sizeof(calib_pwm));
      nvm.getBytes("calib_pwr", calib_pwr, sizeof(calib_pwr));
      Serial.println("[SYSTEM] Wczytano domowa krzywą autokalibracji z NVM.");
  } else {
      Serial.println("[SYSTEM] Brak autokalibracji. System pracuje na uniwersalnej tablicy.");
  }

  SPI.begin(PIN_SPI_SCK, PIN_SPI_MISO, PIN_SPI_MOSI, PIN_SPI_CS);
  if (!licznik_atm.init(PIN_SPI_CS, spiMutex)) {
      Serial.println("[CRITICAL ERROR] Komunikacja SPI z ATM90E32 nie powiodla sie!");
  } else { Serial.println("[ATM] Inicjalizacja zakonczona sukcesem."); }

  LittleFS.begin(true);
  for(int i = 0; i < 60; i++) live_history[i] = 0.0;

  WiFi.mode(WIFI_STA); WiFi.begin(WIFI_SSID, WIFI_PASS); last_wifi_attempt = millis();
  ws.onEvent(onWsEvent); server.addHandler(&ws);
  server.serveStatic("/", LittleFS, "/").setDefaultFile("index.html"); 
  ElegantOTA.begin(&server); server.begin(); 
  
  xTaskCreate(ControlTask, "Control_Task", 8192, NULL, 2, NULL);
}

// ====================================================================
// LOOP (Zadania niekrytyczne czasowo)
// ====================================================================
void loop() {
  static unsigned long rst_start = 0;
  
  polaczWiFi(); ws.cleanupClients(); ElegantOTA.loop();
  
  if (millis() - last_led_update >= 50) { last_led_update = millis(); aktualizujStanIKolory(); }
  aktualizujZolteDiody();
  
  if (digitalRead(PIN_RST_IN) == LOW) {
      if (rst_start == 0) rst_start = millis();
      if (millis() - rst_start > 5000) {
          nvm.putDouble("exp_kwh", total_export_kwh); nvm.putDouble("imp_kwh", total_import_kwh);
          zapiszKolejkeDoNVM(); delay(100); ESP.restart();
      }
  } else { rst_start = 0; }

  ssr_v = (analogRead(PIN_SSR_SENSE) * 3.3 / 4095.0) * 3.0;
  
  if (millis() - last_ws_update >= 1000) { 
      last_ws_update = millis(); obliczMocGrzalki();
      static unsigned long last_energy_read = 0;
      if (millis() - last_energy_read >= 10000) {
          last_energy_read = millis();
          double re = licznik_atm.getExportEnergy(); double ri = licznik_atm.getImportEnergy();
          if (re > 0 || ri > 0) {
              total_export_kwh += re; today_export_kwh += re; total_import_kwh += ri; today_import_kwh += ri; 
          }
      }
      struct tm ti;
      if (getLocalTime(&ti) && ti.tm_year > 123) {
          static int last_sync_min = -1;
          if (ti.tm_min != last_sync_min) {
              last_sync_min = ti.tm_min;
              if (ti.tm_hour == 0 && ti.tm_min == 0) { today_export_kwh = 0; today_import_kwh = 0; }
              bool add_to_q = (ti.tm_min == 0 || ti.tm_min == 30 || (ti.tm_hour == 23 && ti.tm_min == 59));
              if (add_to_q) {
                  time_t now; time(&now);
                  dodajDoKolejki((uint32_t)now, today_export_kwh, today_import_kwh, (ti.tm_hour == 0 && ti.tm_min == 5));
              }
              nvm.putDouble("exp_kwh", total_export_kwh); nvm.putDouble("imp_kwh", total_import_kwh);
          }
      }
      for(int i=0; i<59; i++) live_history[i] = live_history[i+1];
      live_history[59] = ema_p_total; wyslijDaneWebsocket(true);
  }

  if (queue_size > 0 && millis() - last_google_try >= 15000) {
    last_google_try = millis(); rozladujKolejkeDoGoogle();
  }
  
  // --- OBSŁUGA KOMEND SERIAL (TESTY I KALIBRACJA) ---
  if (Serial.available()) {
      String cmd = Serial.readStringUntil('\n');
      cmd.trim();
      
      if (cmd == "HEATER_OFF") {
          force_off_test = true;
          Serial.println("[SYSTEM] TEST: Wymuszono wyłączenie grzałki!");
      } 
      else if (cmd == "HEATER_ON") {
          force_off_test = false;
          Serial.println("[SYSTEM] TEST: Przywrócono automatykę grzałki.");
      } 
      // === NOWE KOMENDY AUTOKALIBRACJI ===
      else if (cmd == "HEATER_CAL") {
          if (!calibrator.isRunning()) calibrator.start();
          else Serial.println("[SYSTEM] Kalibracja już trwa!");
      } 
      else if (cmd == "HEATER_CAL_DATA") {
          if (is_calibrated) {
              Serial.println("\n--- DANE DO EXCELA (CSV) ---");
              Serial.println("PWM,NAPIECIE_V,MOC_W");
              for(int i = 0; i < 21; i++) {
                  // Wyliczamy teoretyczne napięcie 0-10V na podstawie PWM (dla estetyki wykresu)
                  float v_approx = (calib_pwm[i] / 1023.0f) * 10.0f; 
                  Serial.printf("%d,%.2f,%.2f\n", calib_pwm[i], v_approx, calib_pwr[i]);
              }
              Serial.println("----------------------------\n");
          } else {
              Serial.println("[SYSTEM] Brak danych. Wykonaj najpierw HEATER_CAL.");
          }
      }
      else if (cmd == "HEATER_CAL_CLEAR") {
          is_calibrated = false;
          nvm.putBool("is_calibrated", false);
          Serial.println("[SYSTEM] Skasowano dane kalibracji. Powrót do tablicy domyślnej.");
      }
  }

  static unsigned long last_status_log = 0;
  if (millis() - last_status_log >= 10000) {
      last_status_log = millis();
      String ip = (WiFi.status() == WL_CONNECTED) ? WiFi.localIP().toString() : "OFFLINE";
      Serial.printf("[STATUS] Grzałka: %s | SSR_V: %.2fV | IP: %s\n", 
          force_off_test ? "WYMUSZONY_OFF" : (aktualne_pwm > 0 ? "PRACUJE" : "STOP"), ssr_v, ip.c_str());
  }
}